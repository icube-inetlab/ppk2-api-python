"""Calibration metadata: reading it off the wire and parsing it.

A silent failure here leaves the default modifiers in place, and every current
the device reports afterwards is wrong while looking perfectly plausible. The
tests therefore check both the returned status and the resulting calibration.

The sample metadata mirrors a real capture (values from
``tests/data/ppk2_raw_ampere.raw.gz`` in the parent project): scalar entries come
back as strings, per-range entries as floats.
"""

import pytest

from helpers import connected_device
from ppk2 import PPK2_API

METADATA = (
    "Calibrated: 0\n"
    "R0: 1001.8612670898438\n"
    "R1: 101.95112609863281\n"
    "R2: 10.343507766723633\n"
    "R3: 0.9730312824249268\n"
    "R4: 0.056791845709085464\n"
    "GS0: 1e-19\n"
    "GS1: 136.95933532714844\n"
    "GS2: 21.96331024169922\n"
    "GS3: 3.064640998840332\n"
    "GS4: 0.09343737363815308\n"
    "O0: 141.4813232421875\n"
    "S0: -1.1439411196079e-07\n"
    "HW: 7438\n"
    "IA: 58\n"
    "END\n"
)


@pytest.fixture
def api(monkeypatch):
    return connected_device(monkeypatch)


class TestParseMetadata:
    def test_stores_scalars_as_strings_and_ranges_as_floats(self, api):
        device, _ = api

        assert device._parse_metadata(METADATA) is True

        assert device.modifiers["Calibrated"] == "0"
        assert device.modifiers["HW"] == "7438"
        assert device.modifiers["IA"] == "58"
        assert device.modifiers["R"] == {
            "0": 1001.8612670898438,
            "1": 101.95112609863281,
            "2": 10.343507766723633,
            "3": 0.9730312824249268,
            "4": 0.056791845709085464,
        }
        assert device.modifiers["GS"]["0"] == 1e-19
        assert device.modifiers["GS"]["4"] == 0.09343737363815308
        assert device.modifiers["O"]["0"] == 141.4813232421875
        assert device.modifiers["S"]["0"] == -1.1439411196079e-07

    def test_leaves_the_default_in_place_for_a_range_the_device_did_not_send(self, api):
        device, _ = api

        device._parse_metadata(METADATA)

        # O1..O4 are absent from METADATA; the constructor defaults must remain.
        assert device.modifiers["O"] == {"0": 141.4813232421875, "1": 0, "2": 0,
                                         "3": 0, "4": 0}
        assert device.modifiers["UG"] == {str(i): 1 for i in range(5)}

    def test_a_null_resistance_is_rejected(self, api):
        # Some PPK2 units report R = 0, which would make the conversion divide
        # by zero. The default must survive.
        device, _ = api

        assert device._parse_metadata("R2: 0.0\nR3: 5.5\nEND\n") is True

        assert device.modifiers["R"]["2"] == 10.15      # untouched default
        assert device.modifiers["R"]["3"] == 5.5

    def test_a_zero_is_accepted_for_the_other_terms(self, api):
        # The guard is specific to R: 0 is a legitimate offset or gain term.
        device, _ = api
        device.modifiers["O"]["1"] = 42.0

        assert device._parse_metadata("O1: 0.0\nEND\n") is True

        assert device.modifiers["O"]["1"] == 0.0

    def test_reports_a_failure_instead_of_raising_on_garbage(self, api):
        device, _ = api

        assert device._parse_metadata("R0: not-a-number\nEND\n") is None

    def test_reports_a_failure_when_no_metadata_was_read(self, api):
        device, _ = api

        assert device._parse_metadata(None) is None

    def test_unrelated_output_leaves_the_calibration_untouched(self, api):
        device, _ = api
        before = {key: dict(value) if isinstance(value, dict) else value
                  for key, value in device.modifiers.items()}

        assert device._parse_metadata("Wrong device\nEND\n") is True

        assert device.modifiers == before


class TestReadMetadata:
    def test_returns_the_payload_once_the_end_marker_is_seen(self, monkeypatch):
        device, _ = connected_device(monkeypatch, chunks=[METADATA.encode()])

        assert device._read_metadata() == METADATA

    def test_accumulates_across_several_reads(self, monkeypatch):
        # On a slow USB CDC link the payload arrives in pieces and the marker
        # itself can straddle two reads.
        device, serial = connected_device(
            monkeypatch, chunks=[b"Calibrated: 0\n", b"R0: 1001.86\nEN", b"D\n"])

        assert device._read_metadata() == "Calibrated: 0\nR0: 1001.86\nEND\n"
        # One read per batch announced by in_waiting, sized by in_waiting.
        assert serial.read_sizes == [14, 14, 2]

    def test_stray_binary_bytes_are_dropped(self, monkeypatch):
        # Samples left over from a previous session are not valid UTF-8; they
        # must not abort the metadata read.
        device, _ = connected_device(
            monkeypatch, chunks=[b"\xff\xfeR0: 1001.86\n", b"END\n"])

        assert device._read_metadata() == "R0: 1001.86\nEND\n"

    def test_returns_none_when_the_marker_never_arrives(self, monkeypatch):
        device, _ = connected_device(monkeypatch, chunks=[b"R0: 1001.86\n"])

        assert device._read_metadata(timeout=0.1) is None

    def test_returns_none_when_nothing_arrives_at_all(self, monkeypatch):
        device, _ = connected_device(monkeypatch)

        assert device._read_metadata(timeout=0.1) is None


class TestGetModifiers:
    def test_requests_the_metadata_and_applies_the_calibration(self, monkeypatch):
        device, serial = connected_device(monkeypatch, chunks=[METADATA.encode()])

        assert device.get_modifiers() is True

        assert serial.writes == [b"\x19"]              # GET_META_DATA
        assert device.modifiers["Calibrated"] == "0"
        assert device.modifiers["R"]["0"] == 1001.8612670898438

    def test_reports_a_failure_when_the_device_stays_silent(self, api, monkeypatch):
        device, serial = api
        monkeypatch.setattr(device, "_read_metadata", lambda *a, **kw: None)

        assert device.get_modifiers() is None

        assert serial.writes == [b"\x19"]
        assert device.modifiers["Calibrated"] is None
        assert device.modifiers["R"]["0"] == 1031.64   # default still in place


class TestListDevices:
    class _Port:
        def __init__(self, device, serial_number, location, product=None,
                     description=""):
            self.device = device
            self.serial_number = serial_number
            self.location = location
            self.product = product
            self.description = description

    @pytest.fixture
    def comports(self, monkeypatch):
        import serial.tools.list_ports

        def install(ports):
            monkeypatch.setattr(serial.tools.list_ports, "comports",
                                lambda: list(ports))

        return install

    def test_keeps_only_the_measurement_interface_of_each_ppk2(self, comports):
        # A PPK2 exposes two CDC interfaces; only the one whose location ends
        # with "1" carries the samples.
        comports([
            self._Port("/dev/ttyACM0", "ABCDEF0123456789", "1-1.2:1.0", "PPK2"),
            self._Port("/dev/ttyACM1", "ABCDEF0123456789", "1-1.2:1.1", "PPK2"),
            self._Port("/dev/ttyACM2", "9876543210FEDCBA", "1-1.3:1.1", "PPK2"),
            self._Port("/dev/ttyUSB0", "0000000000000000", "1-1.4:1.1", "FT232"),
        ])

        assert PPK2_API.list_devices() == [("/dev/ttyACM1", "ABCDEF01"),
                                           ("/dev/ttyACM2", "98765432")]

    def test_returns_an_empty_list_when_no_ppk2_is_connected(self, comports):
        comports([self._Port("/dev/ttyUSB0", "0000", "1-1.4:1.1", "FT232")])

        assert PPK2_API.list_devices() == []

    def test_windows_matches_on_the_description(self, comports, monkeypatch):
        import os

        monkeypatch.setattr(os, "name", "nt")
        comports([
            self._Port("COM3", "ABCDEF0123456789", "1-1.2:1.1", None,
                       "nRF Connect USB CDC ACM (COM3)"),
            self._Port("COM4", "ABCDEF0123456789", "1-1.2:1.0", None,
                       "nRF Connect USB CDC ACM (COM4)"),
            self._Port("COM5", "0000000000000000", "1-1.3:1.1", None,
                       "USB Serial Device (COM5)"),
        ])

        assert PPK2_API.list_devices() == [("COM3", "ABCDEF01")]
