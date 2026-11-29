"""
CrossFlow - An FPGA-Based Adaptive Traffic Intersection Management System
Module 05: crossflow_main.py   (INTEGRATION MODULE - the existing modules are
                                imported as-is and are NOT modified)

Pipeline (one frame / one image):
    frame --> traffic_density.detect_vehicles()          YOLOv8n detection
          --> traffic_density.assign_vehicles_to_rois()  N/S/E/W assignment
          --> traffic_density.calculate_density()        2-bit codes
          --> traffic_packet.encode_packet()             4-byte packet
          --> traffic_packet.verify_checksum()           drop packet if invalid
          --> (optional) uart_transmitter.transmit_packet()

Which existing functions are reused (names/signatures read from the sources):
    vehicle_detection.open_webcam(camera_index)         -> cv2.VideoCapture
    traffic_density.load_image(path)                    -> BGR image
    traffic_density.load_model(model_path)              -> YOLO model
    traffic_density.detect_vehicles(model, image)       -> list of dicts
    traffic_density.validate_rois(rois, image_shape)
    traffic_density.assign_vehicles_to_rois(dets, rois) -> {dir: [dets]}
    traffic_density.calculate_density(assigned)         -> {dir: {...,"code"}}
    traffic_density.draw_rois / draw_detections / draw_results_panel
    traffic_density.print_summary / show_results
    traffic_packet.encode_packet(density, emergency_valid, emergency_direction)
    traffic_packet.verify_checksum(packet)
    uart_transmitter.open_serial_port(port) / transmit_packet(conn, packet)
                    / close_serial_port(conn)             (only with --uart)

Why traffic_density.detect_vehicles() and not vehicle_detection.detect_vehicles():
    The ROI assignment step needs each detection to carry "center" and
    "direction" keys. Only traffic_density's version provides them.
    vehicle_detection's version does not, so it cannot feed the density step.

--------------------------------------------------------------------------
HOW TO RUN (Command Prompt, from the folder containing all project files)
--------------------------------------------------------------------------
    python -m pip install opencv-python ultralytics numpy
    python -m pip install pyserial            (only needed for --uart)

    Webcam, display only (default, UART OFF):
        python crossflow_main.py
        python crossflow_main.py --webcam --camera-index 1

    Static image, display only:
        python crossflow_main.py --image test_intersection.jpg

    See which serial ports exist (sends nothing):
        python crossflow_main.py --list-ports

    Webcam + UART (you MUST name the port yourself):
        python crossflow_main.py --uart --port COM5

    Headless test, 100 frames then exit:
        python crossflow_main.py --no-display --max-frames 100

    Press 'q' in the video window (or Ctrl+C) to quit the webcam mode.

--------------------------------------------------------------------------
TRANSMISSION POLICY  (webcam mode)  -- "send on change + heartbeat"
--------------------------------------------------------------------------
A packet is sent over UART only when one of these is true:

  1. CHANGED   The packet differs from the last one successfully sent, it has
               stayed identical for --stable-frames consecutive frames
               (default 3), and at least --min-interval seconds have passed
               since the last attempt (default 1.0 s).
  2. HEARTBEAT The packet is unchanged but --heartbeat seconds have passed
               since the last attempt (default 5.0 s; 0 disables).

Why this approach:
  * YOLO counts flicker by +/-1 vehicle from frame to frame. Sending on every
    frame (~10-30 packets/s) would flood the log and make the FPGA light
    control chase noise. Requiring a few stable frames and a minimum interval
    filters that out.
  * Sending ONLY on change is fragile: if the FPGA is reset or the first
    packet is lost (UART has no acknowledgement), it would never be
    refreshed. The slow heartbeat re-sends the current state periodically.
  * UART bandwidth is NOT the problem (4 bytes at 9600 baud is ~4 ms); the
    problem is noise and log flooding. Set --heartbeat 0 for strict
    send-on-change, or lower --min-interval for a faster response.
  Static-image mode is one-shot: the packet is sent once (if --uart).

EMERGENCY BYTE: no emergency-vehicle detection exists in the project yet, so
this module always passes emergency_valid=0, emergency_direction=0
(Byte 3 = 0x00). Change EMERGENCY_VALID / EMERGENCY_DIRECTION below only when
a real detector exists.

Python: written for 3.8+ (no newer syntax).
"""

import argparse
import sys
import time

import cv2

# Existing project modules, used unmodified.
import traffic_density as td
import traffic_packet as tp
import vehicle_detection as vd

# NOTE: uart_transmitter is imported lazily (only when --uart / --list-ports
# is used) because it raises ImportError at import time if pyserial is
# missing. This keeps display-only mode working without pyserial.

# ============================================================================
# CONFIGURATION
# ============================================================================
WINDOW_NAME = "CrossFlow - Main"

# No emergency detector exists yet -> always "no emergency".
EMERGENCY_VALID = 0
EMERGENCY_DIRECTION = 0

DEFAULT_MIN_INTERVAL = 1.0      # seconds between transmissions (rate limit)
DEFAULT_HEARTBEAT = 5.0         # seconds between refresh sends (0 = off)
DEFAULT_STABLE_FRAMES = 3       # identical consecutive frames before sending

MAX_CONSECUTIVE_READ_FAILURES = 10   # camera read failures before giving up
MAX_CONSECUTIVE_TX_FAILURES = 3      # serial failures before UART is disabled


# ============================================================================
# SMALL HELPERS
# ============================================================================
def packet_to_hex(packet):
    """b'\\xa5\\x6c\\x00\\x6c' -> 'A5 6C 00 6C' (no dependency on pyserial)."""
    return " ".join(f"{b:02X}" for b in packet)


# ============================================================================
# TRANSMISSION POLICY
# ============================================================================
class TransmitPolicy:
    """Decides WHEN a packet should be sent (see the explanation at the top).

    decide() returns a reason string ("first", "changed", "heartbeat") or None.
    record_attempt() must be called after every send attempt.
    """

    def __init__(self, min_interval, heartbeat, stable_frames):
        self.min_interval = min_interval
        self.heartbeat = heartbeat
        self.stable_frames = stable_frames
        self._candidate = None          # packet currently being observed
        self._candidate_count = 0       # consecutive frames it has been seen
        self._last_sent = None          # last packet SUCCESSFULLY sent
        self._last_attempt_time = None  # time of last attempt (ok or failed)

    def decide(self, packet, now):
        # Track how many consecutive frames produced this exact packet.
        if packet == self._candidate:
            self._candidate_count += 1
        else:
            self._candidate = packet
            self._candidate_count = 1

        if self._candidate_count < self.stable_frames:
            return None                 # still flickering - wait

        since = (None if self._last_attempt_time is None
                 else now - self._last_attempt_time)

        if self._last_sent is None or packet != self._last_sent:
            if since is None or since >= self.min_interval:
                return "first" if self._last_sent is None else "changed"
            return None                 # rate-limited

        if self.heartbeat > 0 and since is not None and since >= self.heartbeat:
            return "heartbeat"
        return None

    def record_attempt(self, packet, now, success):
        self._last_attempt_time = now   # failed attempts are rate-limited too
        if success:
            self._last_sent = packet


# ============================================================================
# OPTIONAL UART LINK (wraps uart_transmitter; disabled unless --uart)
# ============================================================================
class UartLink:
    """Owns the optional serial connection. Never raises to the caller."""

    def __init__(self):
        self.enabled = False
        self.port = None
        self.sent_count = 0
        self.last_reason = "-"
        self._conn = None
        self._failures = 0
        self._uart = None               # the uart_transmitter module

    def open(self, port):
        """Try to open the port. On any failure stay in display-only mode."""
        try:
            import uart_transmitter as uart
        except ImportError as err:
            print(f"[WARNING] UART unavailable: {err}")
            print("[WARNING] Continuing in display-only mode.")
            return False

        self._uart = uart
        try:
            self._conn = uart.open_serial_port(port)
        except uart.UARTError as err:
            print(f"[ERROR] {err}")
            print("[WARNING] Continuing in display-only mode "
                  "(use --list-ports to see available ports).")
            return False

        self.enabled = True
        self.port = port
        return True

    def send(self, packet, reason):
        """Send one packet. Returns True on success, False otherwise."""
        if not self.enabled:
            return False
        try:
            self._uart.transmit_packet(self._conn, packet)
        except ValueError as err:       # packet failed uart_transmitter's checks
            print(f"[ERROR] Packet rejected by UART validation, not sent: {err}")
            return False
        except self._uart.UARTError as err:
            self._failures += 1
            print(f"[ERROR] UART send failed "
                  f"({self._failures}/{MAX_CONSECUTIVE_TX_FAILURES}): {err}")
            if self._failures >= MAX_CONSECUTIVE_TX_FAILURES:
                print("[WARNING] Too many UART failures. Disabling UART; "
                      "continuing in display-only mode.")
                self.close()
                self.enabled = False
            return False

        self._failures = 0
        self.sent_count += 1
        self.last_reason = reason
        return True

    def close(self):
        """Safe to call any number of times."""
        if self._uart is not None:
            self._uart.close_serial_port(self._conn)
        self._conn = None

    def status_text(self, requested):
        if self.enabled:
            return (f"UART: ON {self.port} | sent {self.sent_count} "
                    f"| last: {self.last_reason}")
        if requested:
            return "UART: DISABLED (connection problem) - display only"
        return "UART: OFF (display only)"


# ============================================================================
# CORE ANALYSIS (one frame -> density + validated packet)
# ============================================================================
def analyse_frame(model, frame):
    """Run detection -> ROI assignment -> density -> packet for one frame.

    Returns a dict with detections, density, packet and totals.
    Raises ValueError if the packet cannot be built or fails its checksum
    (the caller then drops that frame's packet).
    """
    detections = td.detect_vehicles(model, frame)
    assigned = td.assign_vehicles_to_rois(detections, td.ROIS)
    density = td.calculate_density(assigned)

    # encode_packet() validates its inputs and raises ValueError itself.
    packet = tp.encode_packet(density,
                              emergency_valid=EMERGENCY_VALID,
                              emergency_direction=EMERGENCY_DIRECTION)

    # verify_checksum() returns False on mismatch and raises ValueError on a
    # malformed packet; treat both as "invalid, do not use".
    if not tp.verify_checksum(packet):
        raise ValueError(f"Checksum verification failed for packet "
                         f"{packet_to_hex(packet)}.")

    return {
        "detections": detections,
        "density": density,
        "packet": packet,
        "total_detected": len(detections),
        "total_in_rois": sum(info["count"] for info in density.values()),
    }


# ============================================================================
# DRAWING
# ============================================================================
def annotate(frame, result, uart_status):
    """Return a copy of 'frame' with ROIs, detections, densities, packet."""
    out = frame.copy()
    td.draw_rois(out, td.ROIS)
    td.draw_detections(out, result["detections"])
    td.draw_results_panel(out, result["density"],
                          result["total_detected"], result["total_in_rois"])

    # Packet + UART status, bottom-left corner.
    scale = td.font_scale_for(out) * 0.6
    line_h = int(34 * scale) + 6
    height = out.shape[0]
    lines = [
        (f"Packet: {packet_to_hex(result['packet'])}  (checksum OK)",
         (0, 255, 255)),
        (uart_status, (255, 255, 255)),
    ]
    y = height - 12 - line_h * (len(lines) - 1)
    for text, color in lines:
        td.draw_text_with_background(out, text, (10, y), (0, 0, 0), color, scale)
        y += line_h
    return out


# ============================================================================
# SOURCE: STATIC IMAGE  (one-shot)
# ============================================================================
def run_image(args, image, model, link):
    """Analyse one image, optionally send the packet once, show the result."""
    try:
        td.validate_rois(td.ROIS, image.shape)
    except ValueError as err:
        print(f"[ERROR] {err}")
        return 1

    try:
        result = analyse_frame(model, image)
    except ValueError as err:
        print(f"[ERROR] Invalid packet, nothing sent: {err}")
        return 1

    td.print_summary(result["density"], result["total_detected"],
                     result["total_in_rois"])
    print(f"[PACKET] {packet_to_hex(result['packet'])}")

    if link.enabled:
        link.send(result["packet"], "one-shot")
    else:
        print("[INFO] UART disabled - packet not transmitted.")

    if not args.no_display:
        annotated = annotate(image, result, link.status_text(args.uart))
        td.show_results(annotated)      # blocks until a key is pressed
    return 0


# ============================================================================
# SOURCE: WEBCAM  (continuous loop)
# ============================================================================
def run_webcam(args, model, link, policy):
    """Continuously analyse webcam frames until 'q', Ctrl+C or --max-frames."""
    try:
        cap = vd.open_webcam(args.camera_index)
    except RuntimeError as err:
        print(f"[ERROR] {err}")
        return 1

    try:
        print("[INFO] CrossFlow running. Press 'q' in the window "
              "(or Ctrl+C) to quit.")
        frames = 0
        read_failures = 0
        rois_checked = False
        last_logged_packet = None
        last_error = None

        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                read_failures += 1
                print(f"[WARNING] Camera read failed "
                      f"({read_failures}/{MAX_CONSECUTIVE_READ_FAILURES}).")
                if read_failures >= MAX_CONSECUTIVE_READ_FAILURES:
                    print("[ERROR] Camera stopped delivering frames. Exiting.")
                    return 1
                time.sleep(0.1)
                continue
            read_failures = 0

            # ROIs are checked once, against the real frame size. The ROIs in
            # traffic_density.py are placeholders for a 1280x720 image.
            if not rois_checked:
                try:
                    td.validate_rois(td.ROIS, frame.shape)
                except ValueError as err:
                    print(f"[ERROR] {err}")
                    return 1
                rois_checked = True

            try:
                result = analyse_frame(model, frame)
            except ValueError as err:
                # Print each distinct error once, not on every frame.
                if str(err) != last_error:
                    print(f"[ERROR] Invalid packet, frame dropped: {err}")
                    last_error = str(err)
                result = None
            else:
                last_error = None

            if result is not None:
                packet = result["packet"]
                now = time.monotonic()

                # Console log only when the packet changes (not every frame).
                if packet != last_logged_packet:
                    td.print_summary(result["density"],
                                     result["total_detected"],
                                     result["total_in_rois"])
                    print(f"[PACKET] {packet_to_hex(packet)}")
                    last_logged_packet = packet

                if link.enabled:
                    reason = policy.decide(packet, now)
                    if reason is not None:
                        ok_sent = link.send(packet, reason)
                        policy.record_attempt(packet, now, ok_sent)

                if not args.no_display:
                    shown = annotate(frame, result, link.status_text(args.uart))
                    cv2.imshow(WINDOW_NAME, shown)
            elif not args.no_display:
                cv2.imshow(WINDOW_NAME, frame)      # raw frame, no overlay

            if not args.no_display:
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    print("[INFO] 'q' pressed. Shutting down.")
                    break

            frames += 1
            if args.max_frames and frames >= args.max_frames:
                print(f"[INFO] Reached --max-frames ({args.max_frames}).")
                break
        return 0
    finally:
        cap.release()                   # always release the camera


# ============================================================================
# COMMAND LINE
# ============================================================================
def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(
        description="CrossFlow main application: detection -> density -> "
                    "packet -> (optional) UART. UART is OFF by default.")

    source = parser.add_mutually_exclusive_group()
    source.add_argument("--webcam", action="store_true",
                        help="use the webcam (default if no source is given)")
    source.add_argument("--image", metavar="PATH", nargs="?",
                        const=td.IMAGE_PATH, default=None,
                        help="analyse one static image instead of the webcam "
                             f"(default file if no PATH: {td.IMAGE_PATH})")
    parser.add_argument("--camera-index", type=int, default=vd.CAMERA_INDEX,
                        help=f"webcam index (default: {vd.CAMERA_INDEX})")

    parser.add_argument("--uart", action="store_true",
                        help="enable UART transmission (OFF by default); "
                             "requires --port")
    parser.add_argument("--port", metavar="COMx",
                        help="serial port to use with --uart, e.g. COM5. "
                             "There is deliberately NO default.")
    parser.add_argument("--list-ports", action="store_true",
                        help="list serial ports and exit (sends nothing)")

    parser.add_argument("--min-interval", type=float,
                        default=DEFAULT_MIN_INTERVAL, metavar="SEC",
                        help="minimum seconds between transmissions "
                             f"(default: {DEFAULT_MIN_INTERVAL})")
    parser.add_argument("--heartbeat", type=float, default=DEFAULT_HEARTBEAT,
                        metavar="SEC",
                        help="re-send an unchanged packet every SEC seconds; "
                             f"0 = send only on change (default: "
                             f"{DEFAULT_HEARTBEAT})")
    parser.add_argument("--stable-frames", type=int,
                        default=DEFAULT_STABLE_FRAMES, metavar="N",
                        help="frames a packet must stay identical before it "
                             f"is sent (default: {DEFAULT_STABLE_FRAMES})")

    parser.add_argument("--no-display", action="store_true",
                        help="do not open any window (headless)")
    parser.add_argument("--max-frames", type=int, default=0, metavar="N",
                        help="webcam mode: stop after N frames (0 = no limit)")

    args = parser.parse_args(argv)

    # ---- validate option combinations ------------------------------------
    if args.uart and not (args.port and args.port.strip()):
        parser.error("--uart requires --port (e.g. --port COM5). "
                     "Use --list-ports to see what exists; the program never "
                     "guesses a port.")
    if args.port and not args.uart:
        print("[WARNING] --port was given without --uart; UART stays OFF.")
    if args.min_interval < 0 or args.heartbeat < 0:
        parser.error("--min-interval and --heartbeat must be >= 0.")
    if args.stable_frames < 1:
        parser.error("--stable-frames must be >= 1.")
    if args.max_frames < 0:
        parser.error("--max-frames must be >= 0.")
    return args


# ============================================================================
# MAIN
# ============================================================================
def main(argv=None):
    args = parse_arguments(argv)

    if args.list_ports:
        try:
            import uart_transmitter as uart
        except ImportError as err:
            print(f"[ERROR] {err}")
            return 1
        uart.list_available_ports()
        return 0

    link = UartLink()
    policy = TransmitPolicy(args.min_interval, args.heartbeat,
                            args.stable_frames)

    try:
        # Static image: load it first so a missing file fails fast, before
        # the (slow) model load.
        image = None
        if args.image is not None:
            try:
                image = td.load_image(args.image)
            except (FileNotFoundError, RuntimeError) as err:
                print(f"[ERROR] {err}")
                return 1

        model = td.load_model()             # RuntimeError if it fails

        if args.uart:                       # explicit opt-in only
            link.open(args.port)            # failure -> display-only mode

        if image is not None:
            return run_image(args, image, model, link)
        return run_webcam(args, model, link, policy)

    except KeyboardInterrupt:
        print("\n[INFO] Interrupted by user.")
        return 0
    except RuntimeError as err:
        print(f"[ERROR] {err}")
        return 1
    except Exception as err:                # last line of defence
        print(f"[ERROR] Unexpected failure: {type(err).__name__}: {err}")
        return 1
    finally:
        # Always runs: normal exit, 'q', Ctrl+C or an exception.
        link.close()
        cv2.destroyAllWindows()
        print("[INFO] Cleanup complete. Goodbye.")


if __name__ == "__main__":
    sys.exit(main())
