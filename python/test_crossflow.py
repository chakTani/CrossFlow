"""
CrossFlow - An FPGA-Based Adaptive Traffic Intersection Management System
Module 06: test_crossflow.py   (system-level test suite, unittest only)

Test groups
    1. Density classification      traffic_density.classify_density / calculate_density
    2. Packet protocol             traffic_packet.*
    3. ROI assignment              traffic_density.assign_vehicles_to_rois (ACTUAL td.ROIS)
    4. Main pipeline integration   crossflow_main.analyse_frame (only detect_vehicles is mocked)
    5. Transmission policy         crossflow_main.TransmitPolicy (explicit timestamps)

Hardware independence
    No webcam, no YOLO weights, no serial port/FPGA, no image file, no GUI.
    SafeTestCase replaces cv2.VideoCapture, cv2.imread, cv2.imshow, cv2.waitKey,
    the YOLO class (both modules) and serial.Serial (if pyserial is installed)
    with guards that fail the test if they are ever called. These guards are
    safety nets only: none of the functions named in the test groups above is
    mocked, except crossflow_main.td.detect_vehicles in group 4 (as required).
    The SHA-256 of every project source file is compared before/after the run
    to prove that the tests modified nothing.

Synthetic data and the actual ROIs
    Group 3 and 4 use the REAL td.ROIS. Instead of hard-coding pixel positions
    (which change when you calibrate the ROIs), each test asks
    find_probe_points() for a point that lies inside one ROI and outside every
    ROI listed before it, and puts the synthetic vehicles there. If your ROIs
    are so degenerate that no such point exists, the tests fail with a message
    saying which ROI is the problem.

HOW TO RUN (Command Prompt, in the folder containing ALL project files):
    python test_crossflow.py                 <- summary with PASS/FAIL
    python -m unittest test_crossflow -v     <- plain unittest output

Needs: opencv-python, numpy. ultralytics and pyserial are NOT required.
Python 3.8+.
"""

import hashlib
import io
import itertools
import os
import sys
import types
import unittest
from unittest import mock

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import cv2  # noqa: E402

# ---------------------------------------------------------------------------
# Importing ultralytics only imports the library; no model is ever created.
# If it is not installed, a stand-in (that refuses to be instantiated) lets
# the project modules import so the pure-logic tests can still run.
# ---------------------------------------------------------------------------
try:
    import ultralytics  # noqa: F401
    ULTRALYTICS_IS_REAL = True
except ImportError:
    _stub = types.ModuleType("ultralytics")

    class _UnusedYOLO(object):
        def __init__(self, *args, **kwargs):
            raise AssertionError("YOLO must never be instantiated in tests.")

    _stub.YOLO = _UnusedYOLO
    sys.modules["ultralytics"] = _stub
    ULTRALYTICS_IS_REAL = False

try:
    import serial  # only used to install a "never open a port" guard
except ImportError:
    serial = None

import traffic_packet as tp          # noqa: E402
import traffic_density as td         # noqa: E402
import vehicle_detection as vd       # noqa: E402
import crossflow_main as cm          # noqa: E402


# ============================================================================
# SOURCE-FILE PROTECTION
# ============================================================================
PROJECT_FILES = ["vehicle_detection.py", "traffic_density.py",
                 "traffic_packet.py", "uart_transmitter.py",
                 "crossflow_main.py"]
_HASHES_BEFORE = {}


def _sha256(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def setUpModule():
    for name in PROJECT_FILES:
        path = os.path.join(HERE, name)
        if os.path.isfile(path):
            _HASHES_BEFORE[name] = _sha256(path)


def tearDownModule():
    changed = [n for n, digest in _HASHES_BEFORE.items()
               if _sha256(os.path.join(HERE, n)) != digest]
    if changed:
        raise AssertionError("Project files were modified by the tests: "
                             f"{changed}")


# ============================================================================
# SYNTHETIC-DATA HELPERS
# ============================================================================
DIRECTIONS = ("North", "South", "East", "West")

# (vehicle count, expected level, expected 2-bit code)
BOUNDARY_CASES = [
    (0, "LOW", 0), (1, "LOW", 0), (2, "LOW", 0),
    (3, "MEDIUM", 1), (4, "MEDIUM", 1), (5, "MEDIUM", 1),
    (6, "HIGH", 2), (7, "HIGH", 2), (8, "HIGH", 2),
    (9, "VERY HIGH", 3), (15, "VERY HIGH", 3), (50, "VERY HIGH", 3),
]

# Far outside any realistic ROI or image: a vehicle "centered" here belongs to
# no ROI no matter how the ROIs are calibrated.
OUTSIDE_POINT = (-1000000, -1000000)


def _inside(points, xy):
    """True if xy is inside or on the edge of the polygon `points`
    (same rule as assign_vehicles_to_rois: pointPolygonTest >= 0)."""
    polygon = np.array(points, dtype=np.int32)
    return cv2.pointPolygonTest(polygon, (float(xy[0]), float(xy[1])), False) >= 0


def find_probe_points(rois):
    """For every ROI return a point that is inside it and NOT inside any ROI
    that comes earlier in the dict (the first matching ROI wins in
    assign_vehicles_to_rois). Deterministic: vertex-average first, then a
    fixed grid over the ROI's bounding box. Raises AssertionError if none."""
    names = list(rois)
    probes = {}
    for index, name in enumerate(names):
        points = rois[name]
        earlier = [rois[n] for n in names[:index]]
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        candidates = [(int(sum(xs) / len(xs)), int(sum(ys) / len(ys)))]
        steps = 40
        for i in range(steps + 1):
            for j in range(steps + 1):
                candidates.append((
                    int(min(xs) + (max(xs) - min(xs)) * i / steps),
                    int(min(ys) + (max(ys) - min(ys)) * j / steps)))
        for candidate in candidates:
            if _inside(points, candidate) and not any(
                    _inside(other, candidate) for other in earlier):
                probes[name] = candidate
                break
        else:
            raise AssertionError(
                f"No usable test point found for ROI '{name}' in "
                "traffic_density.ROIS (is it degenerate or fully covered by "
                "an earlier ROI?). Fix the ROI or the tests cannot place "
                "synthetic vehicles there.")
    return probes


def make_detection(center, class_id=2):
    """Dictionary with EXACTLY the keys produced by
    traffic_density.detect_vehicles(): class_id, label, confidence, box,
    center, direction (None until assign_vehicles_to_rois fills it in)."""
    cx, cy = center
    return {
        "class_id": class_id,
        "label": td.VEHICLE_CLASSES[class_id],
        "confidence": 0.9,
        "box": (cx - 10, cy - 10, cx + 10, cy + 10),
        "center": (cx, cy),
        "direction": None,
    }


def build_scene(probes, n=0, s=0, e=0, w=0, strays=0):
    """n/s/e/w vehicles at each ROI's probe point (all vehicles may share the
    point - only the count matters), plus `strays` vehicles in no ROI."""
    detections = []
    for name, count in zip(DIRECTIONS, (n, s, e, w)):
        detections.extend(make_detection(probes[name]) for _ in range(count))
    detections.extend(make_detection(OUTSIDE_POINT) for _ in range(strays))
    return detections


def expected_bytes(n, s, e, w, ev=0, ed=0):
    """Independent reference implementation of the packet format."""
    byte2 = (n << 6) | (s << 4) | (e << 2) | w
    byte3 = (ev << 7) | (ed << 5)
    return bytes([0xA5, byte2, byte3, byte2 ^ byte3])


def blank_frame():
    """Synthetic 1280x720 BGR frame (content is irrelevant: detection is
    replaced by synthetic detections in the tests that use it)."""
    return np.zeros((720, 1280, 3), dtype=np.uint8)


class _FakeBox(object):
    """Mimics one ultralytics box (only the attributes detect_vehicles reads)."""

    def __init__(self, class_id, xyxy, conf):
        self.cls = [class_id]
        self.xyxy = [list(xyxy)]
        self.conf = [conf]


class _FakeModel(object):
    """Mimics model.predict(...) -> [result] with iterable .boxes."""

    def __init__(self, boxes):
        self._boxes = boxes

    def predict(self, frame, **kwargs):
        return [types.SimpleNamespace(boxes=self._boxes)]


# ============================================================================
# BASE CLASS: hardware guards + quiet stdout
# ============================================================================
class SafeTestCase(unittest.TestCase):
    """Guards against touching real hardware / files, verified in tearDown
    (so even code that swallows the guard's exception is still caught)."""

    def setUp(self):
        self.stdout = io.StringIO()
        patcher = mock.patch.object(sys, "stdout", self.stdout)
        patcher.start()
        self.addCleanup(patcher.stop)

        def forbidden(message):
            return mock.Mock(side_effect=AssertionError(message))

        self.guards = {}
        targets = [
            (cv2, "VideoCapture", "A webcam must not be opened."),
            (cv2, "imread", "No image file may be read."),
            (cv2, "imshow", "No GUI window may be opened."),
            (cv2, "waitKey", "No GUI event loop may run."),
            (td, "YOLO", "YOLO weights must not be loaded."),
            (vd, "YOLO", "YOLO weights must not be loaded."),
        ]
        if serial is not None:
            targets.append((serial, "Serial",
                            "A serial port must not be opened."))
        for obj, attribute, message in targets:
            guard = forbidden(message)
            self.guards[f"{obj.__name__}.{attribute}"] = guard
            patcher = mock.patch.object(obj, attribute, guard)
            patcher.start()
            self.addCleanup(patcher.stop)

    def tearDown(self):
        for name, guard in self.guards.items():
            self.assertEqual(guard.call_count, 0,
                             f"Hardware guard '{name}' was triggered.")


class RoiProbeMixin(object):
    """Gives a test class self.probes = probe point per direction in td.ROIS."""

    @classmethod
    def setUpClass(cls):
        super(RoiProbeMixin, cls).setUpClass()
        cls.probes = find_probe_points(td.ROIS)


# ============================================================================
# GROUP 1 - DENSITY CLASSIFICATION
# ============================================================================
class TestDensityClassification(SafeTestCase):
    """traffic_density.classify_density(count) -> (level name, 2-bit code)."""

    def test_required_boundary_counts_give_expected_codes(self):
        """0,1,2->0  3,5->1  6,8->2  9,15->3 (the table from the spec)."""
        required = {0: 0, 1: 0, 2: 0, 3: 1, 5: 1, 6: 2, 8: 2, 9: 3, 15: 3}
        for count, code in required.items():
            with self.subTest(count=count):
                self.assertEqual(td.classify_density(count)[1], code)

    def test_level_names_match_codes_for_every_boundary(self):
        """Names LOW/MEDIUM/HIGH/VERY HIGH accompany each code."""
        for count, level, code in BOUNDARY_CASES:
            with self.subTest(count=count):
                self.assertEqual(td.classify_density(count), (level, code))

    def test_every_count_from_0_to_30_is_in_the_right_band(self):
        """No gaps or overlaps between the four bands."""
        for count in range(31):
            if count <= 2:
                expected = 0
            elif count <= 5:
                expected = 1
            elif count <= 8:
                expected = 2
            else:
                expected = 3
            self.assertEqual(td.classify_density(count)[1], expected, count)

    def test_codes_never_decrease_as_count_increases(self):
        """Density is monotonic in the vehicle count."""
        codes = [td.classify_density(c)[1] for c in range(40)]
        self.assertEqual(codes, sorted(codes))

    def test_negative_count_is_not_rejected_and_maps_to_low(self):
        """CHARACTERISATION: classify_density has no input validation, so a
        negative count silently becomes LOW (0). Reported as a limitation."""
        self.assertEqual(td.classify_density(-1), ("LOW", 0))

    def test_non_numeric_count_raises_type_error(self):
        """CHARACTERISATION: strings/None are not rejected explicitly; they
        fail with TypeError only because '<=' cannot compare them."""
        for bad in ("3", None, [3]):
            with self.subTest(value=repr(bad)):
                with self.assertRaises(TypeError):
                    td.classify_density(bad)

    def test_calculate_density_for_all_four_directions(self):
        """calculate_density returns count/level/code/bits for N,S,E,W."""
        assigned = {"North": [object()] * 0, "South": [object()] * 3,
                    "East": [object()] * 6, "West": [object()] * 9}
        density = td.calculate_density(assigned)
        self.assertEqual(list(density), list(DIRECTIONS))
        self.assertEqual(density["North"],
                         {"count": 0, "level": "LOW", "code": 0, "bits": "2'b00"})
        self.assertEqual(density["South"],
                         {"count": 3, "level": "MEDIUM", "code": 1, "bits": "2'b01"})
        self.assertEqual(density["East"],
                         {"count": 6, "level": "HIGH", "code": 2, "bits": "2'b10"})
        self.assertEqual(density["West"],
                         {"count": 9, "level": "VERY HIGH", "code": 3, "bits": "2'b11"})

    def test_calculate_density_handles_empty_input(self):
        """An empty 'assigned' dict gives an empty density dict."""
        self.assertEqual(td.calculate_density({}), {})


# ============================================================================
# GROUP 2 - PACKET PROTOCOL
# ============================================================================
class TestPacketEncoding(SafeTestCase):
    """traffic_packet.encode_packet: exact bytes."""

    def test_all_zero_density_packet(self):
        """N=S=E=W=0 -> A5 00 00 00."""
        packet = tp.encode_packet(tp.make_density(0, 0, 0, 0))
        self.assertEqual(packet, bytes([0xA5, 0x00, 0x00, 0x00]))

    def test_all_maximum_density_packet(self):
        """N=S=E=W=3 -> A5 FF 00 FF."""
        packet = tp.encode_packet(tp.make_density(3, 3, 3, 3))
        self.assertEqual(packet, bytes([0xA5, 0xFF, 0x00, 0xFF]))

    def test_mixed_density_packet(self):
        """N=0 S=1 E=2 W=3 -> A5 1B 00 1B."""
        packet = tp.encode_packet(tp.make_density(0, 1, 2, 3))
        self.assertEqual(packet, bytes([0xA5, 0x1B, 0x00, 0x1B]))

    def test_reversed_mixed_density_packet(self):
        """N=3 S=2 E=1 W=0 -> A5 E4 00 E4 (proves the field order)."""
        packet = tp.encode_packet(tp.make_density(3, 2, 1, 0))
        self.assertEqual(packet, bytes([0xA5, 0xE4, 0x00, 0xE4]))

    def test_packet_is_four_immutable_bytes(self):
        """encode_packet returns a 4-byte bytes object."""
        packet = tp.encode_packet(tp.make_density(1, 1, 1, 1))
        self.assertIsInstance(packet, bytes)
        self.assertEqual(len(packet), 4)

    def test_each_direction_occupies_its_own_two_bits(self):
        """N->[7:6], S->[5:4], E->[3:2], W->[1:0] of Byte 2."""
        shifts = {"North": 6, "South": 4, "East": 2, "West": 0}
        for position, name in enumerate(DIRECTIONS):
            for code in range(4):
                codes = [0, 0, 0, 0]
                codes[position] = code
                packet = tp.encode_packet(tp.make_density(*codes))
                with self.subTest(direction=name, code=code):
                    self.assertEqual(packet[1], code << shifts[name])

    def test_all_256_density_combinations_match_independent_reference(self):
        """Every combination, with and without each emergency direction,
        matches expected_bytes(), has a valid checksum and decodes back."""
        emergencies = [(0, 0)] + [(1, d) for d in range(4)]
        checked = 0
        for codes in itertools.product(range(4), repeat=4):
            for valid, direction in emergencies:
                packet = tp.encode_packet(tp.make_density(*codes),
                                          valid, direction)
                self.assertEqual(
                    packet, expected_bytes(*codes, ev=valid, ed=direction),
                    (codes, valid, direction))
                self.assertTrue(tp.verify_checksum(packet))
                decoded = tp.decode_packet(packet)
                self.assertEqual(
                    [decoded["densities"][n] for n in DIRECTIONS], list(codes))
                checked += 1
        self.assertEqual(checked, 256 * len(emergencies))


class TestPacketDecoding(SafeTestCase):
    """traffic_packet.decode_packet / format_packet."""

    def test_decode_returns_every_field(self):
        """Decoding A5 6C 80 EC gives densities, emergency and checksum."""
        decoded = tp.decode_packet(bytes([0xA5, 0x6C, 0x80, 0xEC]))
        self.assertEqual(decoded["header"], 0xA5)
        self.assertEqual(decoded["densities"],
                         {"North": 1, "South": 2, "East": 3, "West": 0})
        self.assertEqual(decoded["emergency_valid"], 1)
        self.assertEqual(decoded["emergency_direction"], 0)
        self.assertEqual(decoded["reserved_bits"], 0)
        self.assertEqual(decoded["checksum"], 0xEC)
        self.assertTrue(decoded["checksum_ok"])

    def test_encode_then_decode_round_trip(self):
        """What goes into encode_packet comes out of decode_packet."""
        packet = tp.encode_packet(tp.make_density(2, 0, 3, 1), 1, 2)
        decoded = tp.decode_packet(packet)
        self.assertEqual(decoded["densities"],
                         {"North": 2, "South": 0, "East": 3, "West": 1})
        self.assertEqual((decoded["emergency_valid"],
                          decoded["emergency_direction"]), (1, 2))

    def test_decode_accepts_bytearray(self):
        """bytearray packets decode the same as bytes."""
        packet = bytearray(tp.encode_packet(tp.make_density(1, 2, 3, 0)))
        self.assertEqual(tp.decode_packet(packet)["densities"]["East"], 3)

    def test_decode_rejects_wrong_header(self):
        """Any header other than 0xA5 raises ValueError."""
        good = tp.encode_packet(tp.make_density(1, 2, 3, 0))
        for header in (0x00, 0x5A, 0xA4, 0xA6, 0xFF):
            with self.subTest(header=header):
                with self.assertRaises(ValueError):
                    tp.decode_packet(bytes([header]) + good[1:])

    def test_format_packet_contains_hex_and_binary(self):
        """format_packet shows 'A5 6C 00 6C' and the binary form."""
        text = tp.format_packet(tp.encode_packet(tp.make_density(1, 2, 3, 0)))
        self.assertIn("A5 6C 00 6C", text)
        self.assertIn("10100101 01101100 00000000 01101100", text)


class TestChecksum(SafeTestCase):
    """traffic_packet.verify_checksum and corrupted/invalid packets."""

    def setUp(self):
        super(TestChecksum, self).setUp()
        self.good = tp.encode_packet(tp.make_density(2, 1, 0, 3), 1, 2)

    def test_valid_packet_passes(self):
        """A freshly encoded packet verifies as True."""
        self.assertIs(tp.verify_checksum(self.good), True)

    def test_checksum_is_byte2_xor_byte3(self):
        """Byte 4 == Byte 2 XOR Byte 3 (the header is not included)."""
        self.assertEqual(self.good[3], self.good[1] ^ self.good[2])

    def test_wrong_checksum_byte_is_rejected(self):
        """Replacing Byte 4 with any other value makes verification fail."""
        for wrong in range(256):
            if wrong == self.good[3]:
                continue
            packet = bytes(self.good[:3]) + bytes([wrong])
            self.assertIs(tp.verify_checksum(packet), False, wrong)

    def test_every_single_bit_flip_in_bytes_2_to_4_is_detected(self):
        """Flipping any one bit of Byte 2, 3 or 4 breaks the checksum."""
        for index in (1, 2, 3):
            for bit in range(8):
                corrupted = bytearray(self.good)
                corrupted[index] ^= 1 << bit
                with self.subTest(byte=index + 1, bit=bit):
                    self.assertIs(tp.verify_checksum(corrupted), False)

    def test_decode_reports_corruption_without_raising(self):
        """decode_packet flags checksum_ok=False for a corrupted packet."""
        corrupted = bytearray(self.good)
        corrupted[1] ^= 0b100
        self.assertIs(tp.decode_packet(corrupted)["checksum_ok"], False)

    def test_header_is_not_covered_by_the_checksum(self):
        """CHARACTERISATION: a corrupted header still passes
        verify_checksum (by protocol design); decode_packet is what rejects
        it. Callers must not rely on verify_checksum alone for the header."""
        bad_header = bytes([0x00]) + self.good[1:]
        self.assertIs(tp.verify_checksum(bad_header), True)
        with self.assertRaises(ValueError):
            tp.decode_packet(bad_header)

    def test_invalid_packet_lengths_are_rejected(self):
        """Lengths 0,1,2,3,5,8 raise ValueError in verify and decode."""
        for length in (0, 1, 2, 3, 5, 8):
            packet = (self.good * 2)[:length]
            with self.subTest(length=length):
                with self.assertRaises(ValueError):
                    tp.verify_checksum(packet)
                with self.assertRaises(ValueError):
                    tp.decode_packet(packet)

    def test_non_bytes_packets_are_rejected(self):
        """str, list, tuple, int and None are not packets."""
        for bad in ("A5000000", [0xA5, 0, 0, 0], (0xA5, 0, 0, 0), 0xA5, None):
            with self.subTest(type=type(bad).__name__):
                with self.assertRaises(ValueError):
                    tp.verify_checksum(bad)


class TestPacketInvalidDensityInput(SafeTestCase):
    """encode_packet must reject invalid density data with ValueError."""

    def assertRejected(self, *args, **kwargs):
        with self.assertRaises(ValueError):
            tp.encode_packet(*args, **kwargs)

    def test_density_code_out_of_range_in_every_direction(self):
        """Codes 4, 5, 255 and -1 are rejected for N, S, E and W."""
        for position, name in enumerate(DIRECTIONS):
            for bad in (4, 5, 255, -1):
                codes = [0, 0, 0, 0]
                codes[position] = bad
                with self.subTest(direction=name, code=bad):
                    self.assertRejected(tp.make_density(*codes))

    def test_density_code_wrong_type(self):
        """String, float, bool and None codes are rejected."""
        for bad in ("2", 1.0, 2.5, True, False, None):
            density = tp.make_density(0, 0, 0, 0)
            density["East"]["code"] = bad
            with self.subTest(code=repr(bad)):
                self.assertRejected(density)

    def test_missing_direction_is_rejected(self):
        """Dropping any one of the four directions is rejected."""
        for name in DIRECTIONS:
            density = tp.make_density(1, 1, 1, 1)
            del density[name]
            with self.subTest(missing=name):
                self.assertRejected(density)

    def test_malformed_entries_are_rejected(self):
        """Entry without 'code', entry not a dict, density not a dict."""
        no_code = tp.make_density(1, 1, 1, 1)
        del no_code["West"]["code"]
        self.assertRejected(no_code)
        not_dict = tp.make_density(1, 1, 1, 1)
        not_dict["North"] = 2
        self.assertRejected(not_dict)
        for bad in ({}, [0, 1, 2, 3], (0, 1, 2, 3), None, "density", 7):
            with self.subTest(density=repr(bad)):
                self.assertRejected(bad)

    def test_no_partial_packet_is_returned_on_error(self):
        """A rejected call raises; it never yields a half-built packet."""
        result = None
        try:
            result = tp.encode_packet(tp.make_density(4, 0, 0, 0))
        except ValueError:
            pass
        self.assertIsNone(result)


class TestEmergencyDirections(SafeTestCase):
    """Byte 3: emergency_valid[7], emergency_direction[6:5], reserved[4:0]."""

    BASE = (1, 2, 3, 0)         # density byte 0x6C

    def test_north_south_east_west_exact_packets(self):
        """00=N->A5 6C 80 EC, 01=S->A5 6C A0 CC, 10=E->A5 6C C0 AC,
        11=W->A5 6C E0 8C."""
        expected = {
            tp.EMERGENCY_NORTH: "A56C80EC",
            tp.EMERGENCY_SOUTH: "A56CA0CC",
            tp.EMERGENCY_EAST: "A56CC0AC",
            tp.EMERGENCY_WEST: "A56CE08C",
        }
        for direction, hex_text in expected.items():
            packet = tp.encode_packet(tp.make_density(*self.BASE), 1, direction)
            with self.subTest(direction=tp.EMERGENCY_NAMES[direction]):
                self.assertEqual(packet.hex().upper(), hex_text)
                self.assertTrue(tp.verify_checksum(packet))

    def test_constants_are_00_01_10_11(self):
        """Direction constants have the encoded values from the protocol."""
        self.assertEqual((tp.EMERGENCY_NORTH, tp.EMERGENCY_SOUTH,
                          tp.EMERGENCY_EAST, tp.EMERGENCY_WEST), (0, 1, 2, 3))

    def test_decode_returns_the_right_direction_names(self):
        """Each emergency packet decodes to valid=1 and the right direction."""
        names = {0: "North", 1: "South", 2: "East", 3: "West"}
        for direction in range(4):
            decoded = tp.decode_packet(
                tp.encode_packet(tp.make_density(*self.BASE), 1, direction))
            with self.subTest(direction=names[direction]):
                self.assertEqual(decoded["emergency_valid"], 1)
                self.assertEqual(decoded["emergency_direction"], direction)
                self.assertEqual(tp.EMERGENCY_NAMES[direction],
                                 names[direction])

    def test_reserved_bits_are_always_zero(self):
        """Byte 3 bits [4:0] stay 00000 for every emergency setting."""
        for valid, direction in itertools.product((0, 1), range(4)):
            packet = tp.encode_packet(tp.make_density(*self.BASE),
                                      valid, direction)
            self.assertEqual(packet[2] & 0x1F, 0, (valid, direction))

    def test_no_emergency_means_byte3_is_zero(self):
        """Default arguments produce emergency byte 0x00."""
        self.assertEqual(tp.encode_packet(tp.make_density(*self.BASE))[2], 0)

    def test_invalid_emergency_arguments_are_rejected(self):
        """emergency_valid must be int 0/1; direction must be int 0..3."""
        density = tp.make_density(*self.BASE)
        for bad in (2, -1, 255, True, "1", 1.0, None):
            with self.subTest(valid=repr(bad)):
                with self.assertRaises(ValueError):
                    tp.encode_packet(density, emergency_valid=bad)
        for bad in (4, -1, 7, True, "1", 1.5, None):
            with self.subTest(direction=repr(bad)):
                with self.assertRaises(ValueError):
                    tp.encode_packet(density, emergency_valid=1,
                                     emergency_direction=bad)

    def test_direction_bits_are_emitted_even_when_valid_is_zero(self):
        """CHARACTERISATION: emergency_valid=0 with direction=3 still sets
        Byte 3 to 0x60 (direction bits without the valid bit). Harmless if
        the FPGA ignores direction when valid=0, but worth knowing."""
        packet = tp.encode_packet(tp.make_density(*self.BASE), 0, 3)
        self.assertEqual(packet[2], 0x60)
        self.assertTrue(tp.verify_checksum(packet))


# ============================================================================
# GROUP 3 - ROI ASSIGNMENT AND DENSITY (ACTUAL td.ROIS, real functions)
# ============================================================================
class TestRoiAssignmentWithActualRois(RoiProbeMixin, SafeTestCase):
    """traffic_density.assign_vehicles_to_rois / calculate_density."""

    def assign(self, detections):
        return td.assign_vehicles_to_rois(detections, td.ROIS)

    def test_actual_rois_define_all_four_directions(self):
        """td.ROIS has North, South, East, West with >=3 points each."""
        self.assertEqual(set(td.ROIS), set(DIRECTIONS))
        for name, points in td.ROIS.items():
            self.assertGreaterEqual(len(points), 3, name)

    def test_synthetic_detection_has_the_structure_produced_by_the_detector(self):
        """make_detection() has the same keys as td.detect_vehicles() output
        (checked with a fake model - no YOLO inference)."""
        model = _FakeModel([_FakeBox(2, (10, 20, 30, 40), 0.9)])
        real = td.detect_vehicles(model, blank_frame())[0]
        self.assertEqual(set(make_detection((20, 30))), set(real))

    def _assert_single_detection_goes_to(self, direction):
        det = make_detection(self.probes[direction])
        assigned = self.assign([det])
        for name in DIRECTIONS:
            self.assertEqual(len(assigned[name]), 1 if name == direction else 0,
                             f"{name} (vehicle placed in {direction})")
        self.assertIs(assigned[direction][0], det)
        self.assertEqual(det["direction"], direction)

    def test_detection_in_north_is_assigned_to_north(self):
        """A vehicle centered in the North ROI belongs to North only."""
        self._assert_single_detection_goes_to("North")

    def test_detection_in_south_is_assigned_to_south(self):
        """A vehicle centered in the South ROI belongs to South only."""
        self._assert_single_detection_goes_to("South")

    def test_detection_in_east_is_assigned_to_east(self):
        """A vehicle centered in the East ROI belongs to East only."""
        self._assert_single_detection_goes_to("East")

    def test_detection_in_west_is_assigned_to_west(self):
        """A vehicle centered in the West ROI belongs to West only."""
        self._assert_single_detection_goes_to("West")

    def test_empty_detection_list(self):
        """No detections -> four empty lists, all densities LOW/0."""
        assigned = self.assign([])
        self.assertEqual(assigned, {name: [] for name in DIRECTIONS})
        density = td.calculate_density(assigned)
        for name in DIRECTIONS:
            self.assertEqual((density[name]["count"], density[name]["code"]),
                             (0, 0))

    def test_vehicle_outside_every_roi_is_ignored(self):
        """A center in no ROI is not counted and keeps direction None."""
        stray = make_detection(OUTSIDE_POINT)
        assigned = self.assign([stray])
        self.assertEqual(sum(len(v) for v in assigned.values()), 0)
        self.assertIsNone(stray["direction"])

    def test_density_for_all_four_directions_from_real_assignment(self):
        """N=0, S=3, E=6, W=9 vehicles -> codes 0,1,2,3 and the right text."""
        detections = build_scene(self.probes, n=0, s=3, e=6, w=9)
        density = td.calculate_density(self.assign(detections))
        self.assertEqual([density[d]["count"] for d in DIRECTIONS], [0, 3, 6, 9])
        self.assertEqual([density[d]["code"] for d in DIRECTIONS], [0, 1, 2, 3])
        self.assertEqual([density[d]["level"] for d in DIRECTIONS],
                         ["LOW", "MEDIUM", "HIGH", "VERY HIGH"])
        self.assertEqual([density[d]["bits"] for d in DIRECTIONS],
                         ["2'b00", "2'b01", "2'b10", "2'b11"])

    def test_every_boundary_count_in_every_direction(self):
        """Boundary counts are classified correctly in each direction and
        do not leak into the other three."""
        for direction in DIRECTIONS:
            for count, level, code in BOUNDARY_CASES:
                counts = {direction[0].lower(): count}
                detections = build_scene(self.probes, **counts)
                density = td.calculate_density(self.assign(detections))
                with self.subTest(direction=direction, count=count):
                    self.assertEqual(density[direction]["count"], count)
                    self.assertEqual(density[direction]["level"], level)
                    self.assertEqual(density[direction]["code"], code)
                    for other in DIRECTIONS:
                        if other != direction:
                            self.assertEqual(density[other]["count"], 0)

    def test_strays_do_not_affect_density(self):
        """Vehicles outside all ROIs never change any direction's count."""
        detections = build_scene(self.probes, e=4, strays=10)
        density = td.calculate_density(self.assign(detections))
        self.assertEqual([density[d]["count"] for d in DIRECTIONS], [0, 0, 4, 0])

    def test_all_vehicle_classes_count_equally(self):
        """Car(2), motorcycle(3), bus(5), truck(7) each count as 1 vehicle."""
        detections = [make_detection(self.probes["North"], class_id=cid)
                      for cid in (2, 3, 5, 7)]
        density = td.calculate_density(self.assign(detections))
        self.assertEqual(density["North"]["count"], 4)
        self.assertEqual(density["North"]["code"], 1)


class TestRoiAssignmentEdgeCases(SafeTestCase):
    """Boundary rules of assign_vehicles_to_rois, tested with small synthetic
    ROI dicts (the function takes the ROIs as an argument). The actual
    td.ROIS cannot test these: they do not overlap, and their edges are
    whatever you calibrated."""

    SQUARE = [(0, 0), (100, 0), (100, 100), (0, 100)]

    def test_center_exactly_on_an_edge_counts_as_inside(self):
        """pointPolygonTest == 0 (on the edge) is inside; one pixel outside
        is not."""
        rois = {"North": self.SQUARE}
        on_edge = make_detection((0, 50))
        on_corner = make_detection((100, 100))
        outside = make_detection((-1, 50))
        assigned = td.assign_vehicles_to_rois([on_edge, on_corner, outside],
                                              rois)
        self.assertEqual(len(assigned["North"]), 2)
        self.assertIs(assigned["North"][0], on_edge)
        self.assertIs(assigned["North"][1], on_corner)
        self.assertIsNone(outside["direction"])

    def test_overlapping_rois_count_a_vehicle_only_once_first_roi_wins(self):
        """With overlapping ROIs the vehicle belongs to the FIRST ROI in the
        dict only (never double counted)."""
        rois = {"North": self.SQUARE, "South": list(self.SQUARE)}
        det = make_detection((50, 50))
        assigned = td.assign_vehicles_to_rois([det], rois)
        self.assertEqual((len(assigned["North"]), len(assigned["South"])), (1, 0))
        self.assertEqual(det["direction"], "North")
        density = td.calculate_density(assigned)
        self.assertEqual(sum(info["count"] for info in density.values()), 1)


# ============================================================================
# GROUP 4 - MAIN PIPELINE INTEGRATION  (only td.detect_vehicles is mocked)
# ============================================================================
class TestAnalyseFramePipeline(RoiProbeMixin, SafeTestCase):
    """crossflow_main.analyse_frame(model, frame).

    The ONLY replaced function is crossflow_main.td.detect_vehicles.
    assign_vehicles_to_rois, calculate_density, encode_packet and
    verify_checksum all run for real."""

    def run_analyse(self, detections):
        """Run analyse_frame with detect_vehicles returning `detections`.
        Returns (result, model, frame, mock_detect)."""
        model, frame = object(), blank_frame()
        with mock.patch.object(cm.td, "detect_vehicles",
                               return_value=detections) as fake_detect:
            result = cm.analyse_frame(model, frame)
        return result, model, frame, fake_detect

    def test_result_contains_exactly_the_documented_keys(self):
        """detections, density, packet, total_detected, total_in_rois."""
        result, _, _, _ = self.run_analyse(build_scene(self.probes, n=1))
        self.assertEqual(set(result), {"detections", "density", "packet",
                                       "total_detected", "total_in_rois"})

    def test_packet_is_four_bytes_with_header_and_valid_checksum(self):
        """Packet: bytes, length 4, header 0xA5, verify_checksum() True."""
        result, _, _, _ = self.run_analyse(
            build_scene(self.probes, n=3, s=6, e=9, w=1))
        packet = result["packet"]
        self.assertIsInstance(packet, bytes)
        self.assertEqual(len(packet), 4)
        self.assertEqual(packet[0], 0xA5)
        self.assertIs(tp.verify_checksum(packet), True)
        self.assertEqual(packet[3], packet[1] ^ packet[2])

    def test_mixed_scene_gives_expected_packet(self):
        """N=0 S=2 E=3 W=9 -> codes 0,0,1,3 -> A5 07 00 07."""
        result, _, _, _ = self.run_analyse(
            build_scene(self.probes, n=0, s=2, e=3, w=9))
        self.assertEqual(result["packet"].hex().upper(), "A5070007")
        self.assertEqual([result["density"][d]["code"] for d in DIRECTIONS],
                         [0, 0, 1, 3])

    def test_scene_matching_the_spec_mixed_vector(self):
        """Counts 1,4,7,12 -> codes 0,1,2,3 -> A5 1B 00 1B."""
        result, _, _, _ = self.run_analyse(
            build_scene(self.probes, n=1, s=4, e=7, w=12))
        self.assertEqual(result["packet"].hex().upper(), "A51B001B")

    def test_empty_detection_list_gives_all_zero_packet(self):
        """No vehicles -> A5 00 00 00 and zero totals."""
        result, _, _, _ = self.run_analyse([])
        self.assertEqual(result["packet"].hex().upper(), "A5000000")
        self.assertEqual((result["total_detected"], result["total_in_rois"]),
                         (0, 0))
        self.assertEqual(result["detections"], [])

    def test_totals_distinguish_strays_from_vehicles_in_rois(self):
        """total_detected counts everything, total_in_rois only ROI members."""
        result, _, _, _ = self.run_analyse(
            build_scene(self.probes, n=2, w=3, strays=4))
        self.assertEqual(result["total_detected"], 9)
        self.assertEqual(result["total_in_rois"], 5)

    def test_density_dict_is_the_real_calculate_density_output(self):
        """Density has count/level/code/bits for all four directions."""
        result, _, _, _ = self.run_analyse(
            build_scene(self.probes, n=0, s=3, e=6, w=9))
        self.assertEqual(list(result["density"]), list(DIRECTIONS))
        self.assertEqual(result["density"]["West"],
                         {"count": 9, "level": "VERY HIGH", "code": 3,
                          "bits": "2'b11"})

    def test_detect_vehicles_is_called_once_with_model_and_frame(self):
        """analyse_frame forwards (model, frame) unchanged, exactly once."""
        _, model, frame, fake_detect = self.run_analyse(
            build_scene(self.probes, n=1))
        fake_detect.assert_called_once()
        args = fake_detect.call_args[0]
        self.assertIs(args[0], model)
        self.assertIs(args[1], frame)

    def test_returned_detections_are_the_ones_that_were_assigned(self):
        """result['detections'] is the detector's list, with 'direction'
        filled in by the real assign_vehicles_to_rois."""
        detections = build_scene(self.probes, n=1, e=1, strays=1)
        result, _, _, _ = self.run_analyse(detections)
        self.assertIs(result["detections"], detections)
        self.assertEqual([d["direction"] for d in detections],
                         ["North", "East", None])

    def test_no_emergency_is_reported_in_byte3(self):
        """The pipeline never claims an emergency (Byte 3 == 0x00)."""
        result, _, _, _ = self.run_analyse(build_scene(self.probes, n=9))
        self.assertEqual(result["packet"][2], 0x00)

    def test_each_direction_alone_very_high(self):
        """9 vehicles in one direction set only that direction's bits."""
        expected = {"North": 0xC0, "South": 0x30, "East": 0x0C, "West": 0x03}
        for direction in DIRECTIONS:
            counts = {direction[0].lower(): 9}
            result, _, _, _ = self.run_analyse(build_scene(self.probes, **counts))
            with self.subTest(direction=direction):
                self.assertEqual(result["packet"][1], expected[direction])
                self.assertEqual(result["packet"][3], expected[direction])

    def test_every_boundary_count_in_every_direction_reaches_the_packet(self):
        """Boundary counts, per direction, produce the reference packet."""
        for position, direction in enumerate(DIRECTIONS):
            for count, _, code in BOUNDARY_CASES:
                codes = [0, 0, 0, 0]
                codes[position] = code
                counts = {direction[0].lower(): count}
                result, _, _, _ = self.run_analyse(
                    build_scene(self.probes, **counts))
                with self.subTest(direction=direction, count=count):
                    self.assertEqual(result["packet"], expected_bytes(*codes))

    def test_same_input_gives_identical_packets(self):
        """Determinism: two runs on equal scenes give equal packets."""
        first, _, _, _ = self.run_analyse(build_scene(self.probes, n=5, s=6, e=8, w=2))
        second, _, _, _ = self.run_analyse(build_scene(self.probes, n=5, s=6, e=8, w=2))
        self.assertEqual(first["packet"], second["packet"])
        self.assertEqual(first["packet"], expected_bytes(1, 2, 2, 0))


# ============================================================================
# GROUP 5 - TRANSMISSION POLICY (explicit timestamps, no sleeping)
# ============================================================================
class TestTransmitPolicy(SafeTestCase):
    """crossflow_main.TransmitPolicy(min_interval, heartbeat, stable_frames).

    decide(packet, now) -> "first" | "changed" | "heartbeat" | None
    record_attempt(packet, now, success) must be called after each attempt.
    All times are explicit numbers (seconds); nothing sleeps."""

    A = bytes([0xA5, 0x00, 0x00, 0x00])
    B = bytes([0xA5, 0x40, 0x00, 0x40])

    def test_01_first_packet_waits_until_stable_frames_is_reached(self):
        """With stable_frames=3, the 1st and 2nd identical frames give None."""
        policy = cm.TransmitPolicy(1.0, 5.0, 3)
        self.assertIsNone(policy.decide(self.A, 0.0))
        self.assertIsNone(policy.decide(self.A, 0.1))

    def test_02_first_packet_is_sent_after_the_stability_threshold(self):
        """The 3rd identical frame returns the reason 'first'."""
        policy = cm.TransmitPolicy(1.0, 5.0, 3)
        policy.decide(self.A, 0.0)
        policy.decide(self.A, 0.1)
        self.assertEqual(policy.decide(self.A, 0.2), "first")

    def test_03_unchanged_packet_does_not_trigger_transmission(self):
        """After a successful send, identical frames send nothing
        (heartbeat time not yet reached)."""
        policy = cm.TransmitPolicy(1.0, 5.0, 1)
        self.assertEqual(policy.decide(self.A, 0.0), "first")
        policy.record_attempt(self.A, 0.0, True)
        for now in (0.1, 0.5, 1.0, 2.0, 4.9):
            self.assertIsNone(policy.decide(self.A, now), now)

    def test_04_changed_packet_is_sent_after_the_minimum_interval(self):
        """A new stable packet is sent once min_interval has elapsed."""
        policy = cm.TransmitPolicy(1.0, 0, 1)
        policy.decide(self.A, 0.0)
        policy.record_attempt(self.A, 0.0, True)
        self.assertEqual(policy.decide(self.B, 1.0), "changed")

    def test_05_changed_packet_is_not_sent_before_the_minimum_interval(self):
        """A changed packet inside min_interval is held back."""
        policy = cm.TransmitPolicy(1.0, 0, 1)
        policy.decide(self.A, 0.0)
        policy.record_attempt(self.A, 0.0, True)
        self.assertIsNone(policy.decide(self.B, 0.5))
        self.assertIsNone(policy.decide(self.B, 0.99))
        self.assertEqual(policy.decide(self.B, 1.0), "changed")

    def test_06_heartbeat_resends_an_unchanged_packet(self):
        """An unchanged packet is refreshed exactly when heartbeat elapses."""
        policy = cm.TransmitPolicy(1.0, 5.0, 1)
        policy.decide(self.A, 0.0)
        policy.record_attempt(self.A, 0.0, True)
        self.assertIsNone(policy.decide(self.A, 4.99))
        self.assertEqual(policy.decide(self.A, 5.0), "heartbeat")

    def test_07_heartbeat_zero_disables_refresh(self):
        """heartbeat=0 means an unchanged packet is never re-sent."""
        policy = cm.TransmitPolicy(1.0, 0, 1)
        policy.decide(self.A, 0.0)
        policy.record_attempt(self.A, 0.0, True)
        for now in (5.0, 60.0, 3600.0, 1e9):
            self.assertIsNone(policy.decide(self.A, now), now)

    def test_08_failed_attempt_is_rate_limited(self):
        """After a FAILED send the same packet is not retried until
        min_interval has passed, then it is retried as 'first'."""
        policy = cm.TransmitPolicy(1.0, 5.0, 1)
        self.assertEqual(policy.decide(self.A, 0.0), "first")
        policy.record_attempt(self.A, 0.0, False)       # transmission failed
        self.assertIsNone(policy.decide(self.A, 0.2))
        self.assertIsNone(policy.decide(self.A, 0.99))
        self.assertEqual(policy.decide(self.A, 1.0), "first")

    def test_08b_failed_attempt_of_a_changed_packet_keeps_old_packet_as_sent(self):
        """A failed send of B must not count as 'B was sent': B is retried
        as 'changed' after min_interval."""
        policy = cm.TransmitPolicy(1.0, 0, 1)
        policy.decide(self.A, 0.0)
        policy.record_attempt(self.A, 0.0, True)
        self.assertEqual(policy.decide(self.B, 1.0), "changed")
        policy.record_attempt(self.B, 1.0, False)       # fails
        self.assertIsNone(policy.decide(self.B, 1.5))
        self.assertEqual(policy.decide(self.B, 2.0), "changed")

    def test_09_successful_attempt_updates_the_last_successfully_sent_packet(self):
        """After fail-then-success, the packet counts as sent: the policy
        stops asking for it (heartbeat disabled to isolate this)."""
        policy = cm.TransmitPolicy(1.0, 0, 1)
        self.assertEqual(policy.decide(self.A, 0.0), "first")
        policy.record_attempt(self.A, 0.0, False)       # failure: still unsent
        self.assertEqual(policy.decide(self.A, 1.0), "first")
        policy.record_attempt(self.A, 1.0, True)        # success: now "sent"
        for now in (1.1, 2.0, 5.0, 100.0):
            self.assertIsNone(policy.decide(self.A, now), now)
        # ... and a different packet is now judged against A, not "nothing".
        self.assertEqual(policy.decide(self.B, 100.0), "changed")

    def test_flickering_packets_never_become_stable(self):
        """Alternating packets reset the stability counter: nothing is sent."""
        policy = cm.TransmitPolicy(0.0, 0, 3)
        for step in range(12):
            packet = self.A if step % 2 == 0 else self.B
            self.assertIsNone(policy.decide(packet, float(step)), step)

    def test_heartbeat_is_measured_from_the_last_attempt(self):
        """A heartbeat send restarts the heartbeat timer."""
        policy = cm.TransmitPolicy(1.0, 5.0, 1)
        policy.decide(self.A, 0.0)
        policy.record_attempt(self.A, 0.0, True)
        self.assertEqual(policy.decide(self.A, 5.0), "heartbeat")
        policy.record_attempt(self.A, 5.0, True)
        self.assertIsNone(policy.decide(self.A, 9.9))
        self.assertEqual(policy.decide(self.A, 10.0), "heartbeat")


# ============================================================================
# RUNNER WITH A CLEAR PASS/FAIL SUMMARY
# ============================================================================
class _NamedResult(unittest.TextTestResult):
    """Prints 'ClassName.test_name - what it verifies ... ok'."""

    def getDescription(self, test):
        name = f"{type(test).__name__}.{test._testMethodName}"
        doc = test.shortDescription()
        return f"{name} - {doc}" if doc else name


def main():
    print("=" * 72)
    print("CrossFlow system-level test suite (Module 06)")
    print(f"Python {sys.version.split()[0]} | OpenCV {cv2.__version__} | "
          f"ultralytics {'installed' if ULTRALYTICS_IS_REAL else 'not installed (stand-in)'}")
    print("No webcam, YOLO weights, serial port, FPGA or image file is used.")
    print("=" * 72)

    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(stream=sys.stdout, verbosity=2,
                                     resultclass=_NamedResult)
    result = runner.run(suite)

    failed = len(result.failures)
    errors = len(result.errors)
    skipped = len(result.skipped)
    passed = result.testsRun - failed - errors - skipped
    print("=" * 72)
    print(f"Tests run: {result.testsRun} | passed: {passed} | "
          f"failed: {failed} | errors: {errors} | skipped: {skipped}")
    print("OVERALL RESULT: " + ("PASS" if result.wasSuccessful() else "FAIL"))
    print("=" * 72)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
