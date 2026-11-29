"""
CrossFlow - An FPGA-Based Adaptive Traffic Intersection Management System
Module: uart_transmitter.py

Purpose:
    Send the 4-byte CrossFlow packet (built by traffic_packet.py) to the FPGA
    over a serial UART connection using pyserial.

Packet format (defined in traffic_packet.py, unchanged):
    Byte 1: 0xA5 header
    Byte 2: N/S/E/W density values
    Byte 3: emergency information
    Byte 4: Byte 2 XOR Byte 3 (checksum)

UART settings: 9600 baud, 8 data bits, no parity, 1 stop bit (8N1), 1 s timeout.

IMPORTANT - what "success" means here:
    A successful transmit_packet() call means the PC handed all 4 bytes to the
    serial driver. It does NOT prove that the FPGA received or accepted them.
    UART has no acknowledgement; confirm reception on the FPGA side
    (LEDs, logic analyzer, or simulation of traffic_parser.v).

Install the dependency (Command Prompt):
    python -m pip install pyserial

Usage:
    python uart_transmitter.py --list          # list COM ports Windows can see
    python uart_transmitter.py --dry-run       # build + validate, send nothing
    python uart_transmitter.py COM5            # send a demo packet on COM5
    python uart_transmitter.py                 # uses DEFAULT_PORT below (COM3)
"""

import argparse
import sys

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    raise ImportError(
        "pyserial is not installed. Run:  python -m pip install pyserial\n"
        "(If you installed the package named 'serial' by mistake, run "
        "'python -m pip uninstall serial' first, then install 'pyserial'.)"
    ) from None

# Reuse the existing packet module -- it is NOT modified here.
from traffic_packet import (
    HEADER,
    PACKET_LENGTH,
    encode_packet,
    make_density,
    verify_checksum,
)

# ============================================================================
# CONFIGURATION
# ============================================================================
DEFAULT_PORT = "COM3"      # PLACEHOLDER - replace with your real port
                           # (see Device Manager instructions) or pass it on
                           # the command line.
DEFAULT_BAUDRATE = 9600
TIMEOUT_SECONDS = 1


class UARTError(Exception):
    """Raised for any serial-port problem (open failure, write failure, ...)."""


# ============================================================================
# HELPERS
# ============================================================================
def to_hex(data):
    """Format bytes as text, e.g. b'\\xa5\\x6c' -> 'A5 6C'."""
    return " ".join(f"{b:02X}" for b in data)


def list_available_ports():
    """Print every serial port Windows currently reports."""
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[INFO] No serial ports found. Is your USB-UART adapter / FPGA "
              "board plugged in and its driver installed?")
        return
    print("[INFO] Serial ports found:")
    for p in ports:
        print(f"    {p.device:<8} {p.description}")


# ============================================================================
# PACKET VALIDATION
# ============================================================================
def validate_packet(packet):
    """Make sure 'packet' is safe to send. Raises ValueError if it is not.

    Checks, in order: type, length (exactly 4), header (0xA5), checksum.
    """
    if not isinstance(packet, (bytes, bytearray)):
        raise ValueError(f"Packet must be bytes, got {type(packet).__name__}.")

    if len(packet) != PACKET_LENGTH:
        raise ValueError(f"Packet must be exactly {PACKET_LENGTH} bytes, "
                         f"got {len(packet)}.")

    if packet[0] != HEADER:
        raise ValueError(f"Bad header: expected 0x{HEADER:02X}, "
                         f"got 0x{packet[0]:02X}.")

    # Reuse verify_checksum() from traffic_packet.py
    if not verify_checksum(packet):
        expected = packet[1] ^ packet[2]
        raise ValueError(f"Checksum mismatch: expected 0x{expected:02X}, "
                         f"got 0x{packet[3]:02X}.")


# ============================================================================
# SERIAL PORT: OPEN / TRANSMIT / CLOSE
# ============================================================================
def open_serial_port(port, baudrate=DEFAULT_BAUDRATE):
    """Open a serial port configured as 8N1 with a 1 second timeout.

    Returns an open serial.Serial object. Raises UARTError on failure
    (port missing, busy, access denied, invalid settings, ...).
    """
    if not isinstance(port, str) or not port.strip():
        raise UARTError("Port name must be a non-empty string such as 'COM3'.")

    try:
        connection = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,        # 8 data bits
            parity=serial.PARITY_NONE,        # no parity
            stopbits=serial.STOPBITS_ONE,     # 1 stop bit
            timeout=TIMEOUT_SECONDS,          # read timeout
            write_timeout=TIMEOUT_SECONDS,    # don't hang forever on a write
        )
    except serial.SerialException as exc:
        raise UARTError(
            f"Could not open {port}: {exc}\n"
            "  Common causes: wrong COM number, device unplugged, or the port "
            "is already open in another program (PuTTY, Arduino IDE, Vivado "
            "hardware manager, a second copy of this script)."
        ) from exc
    except ValueError as exc:       # e.g. an invalid baud rate
        raise UARTError(f"Invalid serial settings for {port}: {exc}") from exc

    print(f"[INFO] Opened {connection.port} at {baudrate} baud (8N1). "
          "This only means the PC port opened, not that a device is listening.")
    return connection


def transmit_packet(serial_connection, packet):
    """Validate and send one 4-byte packet.

    Raises:
        ValueError: the packet is invalid (nothing is sent).
        UARTError:  the port is closed, the write timed out/failed, or fewer
                    than 4 bytes were written.

    Returns the number of bytes written (always 4 on success).
    """
    # 1. Validate BEFORE touching the port -- never send a bad packet.
    validate_packet(packet)

    # 2. The port must exist and be open.
    if serial_connection is None or not serial_connection.is_open:
        raise UARTError("Serial port is not open.")

    data = bytes(packet)    # make sure we send immutable bytes

    # 3. Write all four bytes in one call.
    try:
        written = serial_connection.write(data)
        serial_connection.flush()     # wait until the OS has sent the bytes out
    except serial.SerialTimeoutException as exc:
        raise UARTError(f"Write timed out after {TIMEOUT_SECONDS} s: {exc}") from exc
    except (serial.SerialException, OSError) as exc:
        # Typical cause: the USB-UART adapter was unplugged mid-run.
        raise UARTError(f"Write failed: {exc}") from exc

    # 4. Confirm that every byte was accepted by the serial driver.
    if written != len(data):
        raise UARTError(f"Only {written} of {len(data)} bytes were written.")

    print(f"[TX] Sent {written} bytes: {to_hex(data)}")
    return written


def close_serial_port(serial_connection):
    """Close the port safely. Does nothing (and never raises) if it is
    None, already closed, or fails while closing."""
    if serial_connection is None:
        return
    try:
        if serial_connection.is_open:
            serial_connection.close()
            print("[INFO] Serial port closed.")
    except Exception as exc:    # closing must never crash the program
        print(f"[WARNING] Problem while closing the serial port: {exc}")


# ============================================================================
# DEMO
# ============================================================================
def build_demo_packet():
    """Make a test packet with traffic_packet.py: N=1, S=2, E=3, W=0, no
    emergency  ->  A5 6C 00 6C"""
    return encode_packet(make_density(1, 2, 3, 0))


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="CrossFlow UART transmitter - sends one demo packet.")
    parser.add_argument("port", nargs="?", default=DEFAULT_PORT,
                        help=f"COM port (default placeholder: {DEFAULT_PORT})")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUDRATE,
                        help=f"baud rate (default: {DEFAULT_BAUDRATE})")
    parser.add_argument("--list", action="store_true",
                        help="list available serial ports and exit")
    parser.add_argument("--dry-run", action="store_true",
                        help="build and validate the packet but send nothing")
    return parser.parse_args()


def main():
    args = parse_arguments()

    if args.list:
        list_available_ports()
        return 0

    # Build and validate the demo packet
    packet = build_demo_packet()
    print(f"[INFO] Demo packet: {to_hex(packet)}")
    try:
        validate_packet(packet)
    except ValueError as err:
        print(f"[ERROR] Invalid packet: {err}")
        return 1

    if args.dry_run:
        print("[DRY RUN] Packet is valid. Nothing was sent (no port opened).")
        return 0

    connection = None
    try:
        connection = open_serial_port(args.port, args.baud)
        transmit_packet(connection, packet)
        print("[INFO] Bytes were handed to the serial port. Check the FPGA side "
              "to confirm they were received.")
    except UARTError as err:
        print(f"[ERROR] {err}")
        list_available_ports()
        return 1
    except ValueError as err:
        print(f"[ERROR] Invalid packet: {err}")
        return 1
    finally:
        close_serial_port(connection)    # always runs, even after an error

    return 0


if __name__ == "__main__":
    sys.exit(main())
