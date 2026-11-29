"""
CrossFlow - An FPGA-Based Adaptive Traffic Intersection Management System
Module: traffic_packet.py

Purpose:
    Convert the four-direction density dictionary produced by
    traffic_density.calculate_density() into the exact 4-byte packet expected
    by the existing Verilog traffic_parser.v.

PACKET PROTOCOL (fixed -- do not change):

    Byte 1 : Header   = 0xA5
    Byte 2 : [7:6] North density   [5:4] South density
             [3:2] East density    [1:0] West density
    Byte 3 : [7]   emergency_valid
             [6:5] emergency_direction (00=N, 01=S, 10=E, 11=W)
             [4:0] 00000
    Byte 4 : Checksum = Byte 2 XOR Byte 3     (the header is NOT included)

Scope:
    - Standard library only (no OpenCV / Ultralytics needed here).
    - NO UART transmission (that is a later module).
    - Does not import or modify traffic_density.py. It only expects the same
      dictionary shape:  {"North": {"code": 0..3, ...}, "South": {...}, ...}

Run the self-test:
    python traffic_packet.py
"""

import sys

# ============================================================================
# PROTOCOL CONSTANTS
# ============================================================================
HEADER = 0xA5
PACKET_LENGTH = 4

# Order matters: the first direction goes in the highest bits of Byte 2.
# (direction name, bit position of the LSB of its 2-bit field in Byte 2)
DENSITY_FIELDS = (
    ("North", 6),   # bits [7:6]
    ("South", 4),   # bits [5:4]
    ("East",  2),   # bits [3:2]
    ("West",  0),   # bits [1:0]
)

# Emergency direction encoding (Byte 3, bits [6:5])
EMERGENCY_NORTH = 0b00
EMERGENCY_SOUTH = 0b01
EMERGENCY_EAST = 0b10
EMERGENCY_WEST = 0b11
EMERGENCY_NAMES = {0: "North", 1: "South", 2: "East", 3: "West"}

# Bit positions / masks used in Byte 3
EMERGENCY_VALID_SHIFT = 7
EMERGENCY_DIRECTION_SHIFT = 5
DENSITY_MASK = 0b11          # a density value is 2 bits wide
DIRECTION_MASK = 0b11        # an emergency direction is 2 bits wide

DENSITY_NAMES = {0: "LOW", 1: "MEDIUM", 2: "HIGH", 3: "VERY HIGH"}


# ============================================================================
# VALIDATION HELPERS
# ============================================================================
def _require_int_in_range(value, low, high, what):
    """Raise ValueError unless 'value' is a real int in [low, high].

    bool is rejected on purpose (True/False are technically ints in Python,
    but passing them here is almost certainly a mistake).
    """
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{what} must be an integer {low}-{high}, "
                         f"got {value!r} ({type(value).__name__}).")
    if not low <= value <= high:
        raise ValueError(f"{what} must be in range {low}-{high}, got {value}.")
    return value


def extract_density_codes(density):
    """Validate the density dictionary and return {direction: code}.

    Checks:
      - 'density' is a dict
      - North, South, East and West are all present
      - each entry is a dict containing an integer "code" from 0 to 3
    """
    if not isinstance(density, dict):
        raise ValueError(f"density must be a dict, got {type(density).__name__}.")

    codes = {}
    for direction, _shift in DENSITY_FIELDS:
        if direction not in density:
            raise ValueError(f"Missing direction '{direction}' in density data.")
        entry = density[direction]
        if not isinstance(entry, dict) or "code" not in entry:
            raise ValueError(f"Entry for '{direction}' must be a dict with a "
                             f"'code' key, got {entry!r}.")
        codes[direction] = _require_int_in_range(
            entry["code"], 0, 3, f"Density code for {direction}")
    return codes


# ============================================================================
# ENCODE
# ============================================================================
def encode_packet(density, emergency_valid=0, emergency_direction=0):
    """Build the 4-byte CrossFlow packet.

    Args:
        density: dict returned by traffic_density.calculate_density().
        emergency_valid: 0 or 1.
        emergency_direction: 0=North, 1=South, 2=East, 3=West.

    Returns:
        bytes of length 4: [header, density byte, emergency byte, checksum]
    """
    # Validate everything BEFORE building anything
    codes = extract_density_codes(density)
    _require_int_in_range(emergency_valid, 0, 1, "emergency_valid")
    _require_int_in_range(emergency_direction, 0, 3, "emergency_direction")

    # ---- Byte 2: four 2-bit densities side by side -------------------------
    # Shift each 2-bit value to its slot, then OR them together.
    #   North << 6 | South << 4 | East << 2 | West << 0
    byte2 = 0
    for direction, shift in DENSITY_FIELDS:
        byte2 |= (codes[direction] & DENSITY_MASK) << shift

    # ---- Byte 3: emergency_valid [7], emergency_direction [6:5], zeros [4:0]
    byte3 = ((emergency_valid << EMERGENCY_VALID_SHIFT)
             | ((emergency_direction & DIRECTION_MASK) << EMERGENCY_DIRECTION_SHIFT))

    # ---- Byte 4: checksum = Byte 2 XOR Byte 3 ------------------------------
    byte4 = byte2 ^ byte3

    return bytes([HEADER, byte2, byte3, byte4])


# ============================================================================
# CHECKSUM + DECODE (for testing)
# ============================================================================
def _check_packet_shape(packet):
    """Make sure 'packet' is a 4-byte bytes-like object."""
    if not isinstance(packet, (bytes, bytearray)):
        raise ValueError(f"Packet must be bytes, got {type(packet).__name__}.")
    if len(packet) != PACKET_LENGTH:
        raise ValueError(f"Packet must be {PACKET_LENGTH} bytes, got {len(packet)}.")


def verify_checksum(packet):
    """Return True if Byte 4 equals Byte 2 XOR Byte 3."""
    _check_packet_shape(packet)
    return packet[3] == (packet[1] ^ packet[2])


def decode_packet(packet):
    """Unpack a 4-byte packet back into readable fields (for testing).

    Raises ValueError if the length or header is wrong. A bad checksum does
    NOT raise; it is reported via the 'checksum_ok' field so tests can inspect it.
    """
    _check_packet_shape(packet)
    if packet[0] != HEADER:
        raise ValueError(f"Bad header: expected 0x{HEADER:02X}, got 0x{packet[0]:02X}.")

    byte2, byte3 = packet[1], packet[2]

    # Shift the wanted field down to bits [1:0], then mask off everything else.
    densities = {direction: (byte2 >> shift) & DENSITY_MASK
                 for direction, shift in DENSITY_FIELDS}

    emergency_valid = (byte3 >> EMERGENCY_VALID_SHIFT) & 0b1
    emergency_direction = (byte3 >> EMERGENCY_DIRECTION_SHIFT) & DIRECTION_MASK
    reserved_bits = byte3 & 0b00011111     # must be 00000

    return {
        "header": packet[0],
        "densities": densities,
        "emergency_valid": emergency_valid,
        "emergency_direction": emergency_direction,
        "reserved_bits": reserved_bits,
        "checksum": packet[3],
        "checksum_ok": verify_checksum(packet),
    }


# ============================================================================
# DISPLAY HELPER
# ============================================================================
def format_packet(packet):
    """Return the packet as hex and binary text for easy inspection."""
    hex_text = " ".join(f"{b:02X}" for b in packet)
    bin_text = " ".join(f"{b:08b}" for b in packet)
    return f"Hex: {hex_text}\n    Bin: {bin_text}"


# ============================================================================
# SELF-TEST
# ============================================================================
def make_density(north, south, east, west):
    """Build a dict shaped like traffic_density.calculate_density() output.

    Only used for testing, so this module needs no OpenCV or YOLO.
    (counts are dummy values; only "code" is used by the encoder)
    """
    result = {}
    for name, code in (("North", north), ("South", south),
                       ("East", east), ("West", west)):
        result[name] = {
            "count": 0,
            "level": DENSITY_NAMES.get(code, "?") if isinstance(code, int) else "?",
            "code": code,
            "bits": f"2'b{code:02b}" if isinstance(code, int) and 0 <= code <= 3 else "?",
        }
    return result


class TestRunner:
    """Tiny pass/fail tracker so the script needs no test framework."""

    def __init__(self):
        self.passed = 0
        self.failed = 0

    def check(self, name, condition, detail=""):
        if condition:
            self.passed += 1
            print(f"  [PASS] {name}")
        else:
            self.failed += 1
            print(f"  [FAIL] {name} {detail}")

    def expect_packet(self, name, density, expected_hex, **emergency):
        """Encode, print, and compare against the hand-calculated packet."""
        packet = encode_packet(density, **emergency)
        print(f"\n{name}")
        print(f"    {format_packet(packet)}")
        expected = bytes.fromhex(expected_hex)
        self.check("bytes match expected " + expected_hex.upper(),
                   packet == expected, f"(got {packet.hex().upper()})")
        self.check("checksum valid", verify_checksum(packet))
        # Round trip: decode and compare with what we put in
        decoded = decode_packet(packet)
        codes = {d: density[d]["code"] for d, _ in DENSITY_FIELDS}
        self.check("round-trip densities",
                   decoded["densities"] == codes, f"(got {decoded['densities']})")
        self.check("round-trip emergency",
                   (decoded["emergency_valid"], decoded["emergency_direction"])
                   == (emergency.get("emergency_valid", 0),
                       emergency.get("emergency_direction", 0)))
        self.check("reserved bits are 00000", decoded["reserved_bits"] == 0)
        return packet

    def expect_error(self, name, func, *args, **kwargs):
        """Call func and require it to raise ValueError."""
        try:
            func(*args, **kwargs)
        except ValueError as err:
            self.check(f"{name} -> rejected", True)
            print(f"         ({err})")
        else:
            self.check(f"{name} -> rejected", False, "(no error was raised)")


def run_self_test():
    t = TestRunner()

    print("=" * 64)
    print("CrossFlow traffic_packet.py - self-test")
    print("=" * 64)

    # ---- 1-3: density patterns ---------------------------------------------
    print("\n--- Density patterns (no emergency) ---")
    t.expect_packet("TEST 1: all densities 0 (00 00 00 00)",
                    make_density(0, 0, 0, 0), "A5000000")
    t.expect_packet("TEST 2: all densities 3 (11 11 11 11)",
                    make_density(3, 3, 3, 3), "A5FF00FF")
    t.expect_packet("TEST 3a: N=0 S=1 E=2 W=3 (00 01 10 11)",
                    make_density(0, 1, 2, 3), "A51B001B")
    t.expect_packet("TEST 3b: N=3 S=2 E=1 W=0 (11 10 01 00) - reversed order",
                    make_density(3, 2, 1, 0), "A5E400E4")

    # ---- 4: emergency in each direction ------------------------------------
    print("\n--- Emergency requests (density N=1 S=2 E=3 W=0 -> Byte 2 = 0x6C) ---")
    base = make_density(1, 2, 3, 0)
    t.expect_packet("TEST 4a: emergency North (valid=1, dir=00)", base, "A56C80EC",
                    emergency_valid=1, emergency_direction=EMERGENCY_NORTH)
    t.expect_packet("TEST 4b: emergency South (valid=1, dir=01)", base, "A56CA0CC",
                    emergency_valid=1, emergency_direction=EMERGENCY_SOUTH)
    t.expect_packet("TEST 4c: emergency East  (valid=1, dir=10)", base, "A56CC0AC",
                    emergency_valid=1, emergency_direction=EMERGENCY_EAST)
    t.expect_packet("TEST 4d: emergency West  (valid=1, dir=11)", base, "A56CE08C",
                    emergency_valid=1, emergency_direction=EMERGENCY_WEST)

    # ---- 5: invalid inputs --------------------------------------------------
    print("\n--- Invalid inputs (all must be rejected) ---")
    good = make_density(1, 1, 1, 1)

    missing = make_density(1, 1, 1, 1)
    del missing["East"]
    t.expect_error("TEST 5a: missing direction 'East'", encode_packet, missing)

    t.expect_error("TEST 5b: density code 4 (too high)",
                   encode_packet, make_density(4, 0, 0, 0))
    t.expect_error("TEST 5c: density code -1 (negative)",
                   encode_packet, make_density(0, -1, 0, 0))
    t.expect_error("TEST 5d: density code '2' (string)",
                   encode_packet, make_density(0, 0, "2", 0))
    t.expect_error("TEST 5e: density code 1.0 (float)",
                   encode_packet, make_density(0, 0, 0, 1.0))
    t.expect_error("TEST 5f: density code True (bool)",
                   encode_packet, make_density(True, 0, 0, 0))

    no_code = make_density(1, 1, 1, 1)
    del no_code["North"]["code"]
    t.expect_error("TEST 5g: entry without 'code' key", encode_packet, no_code)
    t.expect_error("TEST 5h: density is not a dict", encode_packet, [0, 1, 2, 3])

    t.expect_error("TEST 5i: emergency_valid = 2",
                   encode_packet, good, emergency_valid=2)
    t.expect_error("TEST 5j: emergency_valid = -1",
                   encode_packet, good, emergency_valid=-1)
    t.expect_error("TEST 5k: emergency_direction = 4",
                   encode_packet, good, emergency_valid=1, emergency_direction=4)
    t.expect_error("TEST 5l: emergency_direction = -1",
                   encode_packet, good, emergency_valid=1, emergency_direction=-1)

    # ---- 6: decoder / checksum sanity --------------------------------------
    print("\n--- Decoder and checksum checks ---")
    packet = encode_packet(make_density(2, 1, 0, 3))
    corrupted = bytearray(packet)
    corrupted[1] ^= 0b00000100        # flip one bit in Byte 2
    t.check("TEST 6a: corrupted packet fails checksum",
            not verify_checksum(corrupted))
    t.check("TEST 6b: decode reports checksum_ok=False for corrupted packet",
            decode_packet(corrupted)["checksum_ok"] is False)
    t.expect_error("TEST 6c: packet too short", decode_packet, packet[:3])
    t.expect_error("TEST 6d: wrong header",
                   decode_packet, bytes([0x5A]) + packet[1:])
    t.expect_error("TEST 6e: verify_checksum on non-bytes",
                   verify_checksum, "A5000000")

    # ---- Summary ------------------------------------------------------------
    print("\n" + "=" * 64)
    print(f"Result: {t.passed} passed, {t.failed} failed")
    print("=" * 64)
    return t.failed == 0


if __name__ == "__main__":
    sys.exit(0 if run_self_test() else 1)
