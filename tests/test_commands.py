"""Serial command encoding and device lifecycle.

Every test asserts the exact bytes put on the wire: the PPK2 has no
acknowledgement, so a wrong opcode or a swapped argument is silent on the host
and only shows up as a device that does not measure.
"""

import struct

import pytest

from helpers import ExplodingSerial, FakeSerial, connected_device
from ppk2 import PPK2_API, PPK2_Modes, PPK2ConfigurationError


@pytest.fixture
def api(monkeypatch):
    device, serial = connected_device(monkeypatch)
    yield device, serial


class TestConstructor:
    def test_opens_the_port_with_the_caller_arguments_and_forces_the_baudrate(
            self, monkeypatch):
        device, serial = connected_device(monkeypatch, timeout=1, exclusive=True)

        assert serial.init_kwargs == {"port": "/dev/ttyFAKE",
                                      "timeout": 1, "exclusive": True}
        assert serial.baudrate == 115200

    def test_installs_the_default_calibration_and_decode_state(self, api):
        device, _ = api

        assert device.modifiers["R"] == {"0": 1031.64, "1": 101.65, "2": 10.15,
                                         "3": 0.94, "4": 0.043}
        assert device.modifiers["Calibrated"] is None
        for key in ("GS", "GI", "UG"):
            assert device.modifiers[key] == {str(i): 1 for i in range(5)}
        for key in ("O", "S", "I"):
            assert device.modifiers[key] == {str(i): 0 for i in range(5)}

        assert device.adc_mult == 1.0986328125e-05
        assert (device.vdd_low, device.vdd_high) == (800, 5000)
        assert device.current_vdd is None
        assert device.mode is None
        assert device.remainder == {"sequence": b"", "len": 0}
        assert device.after_spike == 0
        assert (device.spike_filter_alpha, device.spike_filter_alpha5,
                device.spike_filter_samples) == (0.18, 0.06, 3)


class TestPackStruct:
    @pytest.mark.parametrize(
        "command, expected",
        [
            ((0x19,), b"\x19"),
            ((13, 12, 228), b"\x0d\x0c\xe4"),
            ((0, 255), b"\x00\xff"),
        ],
    )
    def test_packs_one_unsigned_byte_per_value(self, api, command, expected):
        device, _ = api
        assert device._pack_struct(command) == expected

    def test_rejects_a_value_that_does_not_fit_in_a_byte(self, api):
        device, _ = api
        with pytest.raises(struct.error):
            device._pack_struct((256,))


class TestSourceVoltageEncoding:
    """(byte1, byte2) is a 16-bit big-endian value equal to the voltage in mV."""

    @pytest.mark.parametrize(
        "millivolts, expected",
        [
            (800, (3, 32)),        # documented lowest setting
            (801, (3, 33)),
            (1000, (3, 232)),
            (2000, (7, 208)),      # crosses a byte boundary
            (3300, (12, 228)),
            (5000, (19, 136)),     # documented highest setting
        ],
    )
    def test_encodes_the_documented_pairs(self, api, millivolts, expected):
        device, _ = api
        assert device._convert_source_voltage(millivolts) == expected

    @pytest.mark.parametrize("millivolts", [800, 1234, 3300, 4999, 5000])
    def test_the_two_bytes_recombine_into_the_requested_voltage(self, api, millivolts):
        device, _ = api
        byte1, byte2 = device._convert_source_voltage(millivolts)

        assert byte1 * 256 + byte2 == millivolts
        assert 0 <= byte2 <= 255

    @pytest.mark.parametrize("millivolts", [799, 500, 0, -1000])
    def test_clamps_below_the_minimum(self, api, millivolts):
        device, _ = api
        assert device._convert_source_voltage(millivolts) == (3, 32)

    @pytest.mark.parametrize("millivolts", [5001, 6000, 100000])
    def test_clamps_above_the_maximum(self, api, millivolts):
        device, _ = api
        assert device._convert_source_voltage(millivolts) == (19, 136)


class TestCommands:
    def test_set_source_voltage_writes_regulator_set_and_records_the_voltage(self, api):
        device, serial = api

        device.set_source_voltage(3300)

        assert serial.writes == [b"\x0d\x0c\xe4"]     # REGULATOR_SET, 12, 228
        assert device.current_vdd == 3300

    def test_set_source_voltage_records_the_clamped_request_as_asked(self, api):
        device, serial = api

        device.set_source_voltage(6000)

        assert serial.writes == [b"\x0d\x13\x88"]     # clamped to 5000 mV
        assert device.current_vdd == 6000

    @pytest.mark.parametrize(
        "state, expected",
        [("ON", [b"\x0c\x01"]), ("OFF", [b"\x0c\x00"])],
    )
    def test_toggle_dut_power(self, api, state, expected):
        device, serial = api

        device.toggle_DUT_power(state)

        assert serial.writes == expected

    @pytest.mark.parametrize("state", ["on", "off", "", "TOGGLE"])
    def test_toggle_dut_power_ignores_an_unknown_state(self, api, state):
        device, serial = api

        device.toggle_DUT_power(state)

        assert serial.writes == []

    def test_use_ampere_meter(self, api):
        device, serial = api

        device.use_ampere_meter()

        assert serial.writes == [b"\x11\x01"]         # SET_POWER_MODE, 1
        assert device.mode == PPK2_Modes.AMPERE_MODE

    def test_use_source_meter(self, api):
        device, serial = api

        device.use_source_meter()

        assert serial.writes == [b"\x11\x02"]         # SET_POWER_MODE, 2
        assert device.mode == PPK2_Modes.SOURCE_MODE

    def test_the_two_modes_do_not_share_an_argument(self, api):
        device, serial = api

        device.use_ampere_meter()
        device.use_source_meter()

        assert serial.writes == [b"\x11\x01", b"\x11\x02"]
        assert PPK2_Modes.AMPERE_MODE != PPK2_Modes.SOURCE_MODE

    def test_stop_measuring(self, api):
        device, serial = api

        device.stop_measuring()

        assert serial.writes == [b"\x07"]             # AVERAGE_STOP

    def test_get_data_reads_one_full_chunk(self, monkeypatch):
        payload = bytes(range(256)) * 4
        device, serial = connected_device(monkeypatch, chunks=[payload])

        assert device.get_data() == payload
        assert serial.read_sizes == [1024]


class TestStartMeasuring:
    def test_starts_once_the_voltage_is_known(self, api):
        device, serial = api
        device.use_source_meter()
        device.set_source_voltage(3300)
        serial.writes.clear()

        device.start_measuring()

        assert serial.writes == [b"\x06"]             # AVERAGE_START

    def test_refuses_to_start_in_source_mode_without_an_output_voltage(self, api):
        device, serial = api
        device.use_source_meter()
        serial.writes.clear()

        with pytest.raises(PPK2ConfigurationError,
                           match=r"^Output voltage not set!$"):
            device.start_measuring()

        assert serial.writes == []

    def test_refuses_to_start_in_ampere_mode_without_an_input_voltage(self, api):
        device, serial = api
        device.use_ampere_meter()
        serial.writes.clear()

        with pytest.raises(PPK2ConfigurationError,
                           match=r"^Input voltage not set!$"):
            device.start_measuring()

        assert serial.writes == []


class TestErrorHandling:
    def test_a_failing_write_is_logged_and_does_not_propagate(self, monkeypatch,
                                                              caplog):
        monkeypatch.setattr("ppk2.ppk2.EfficientSerial",
                            lambda port, **kwargs: ExplodingSerial(port=port, **kwargs))
        device = PPK2_API("/dev/ttyFAKE")

        device.stop_measuring()

        assert "port disconnected" in caplog.text
        assert [record.levelname for record in caplog.records] == ["ERROR"]


class TestClose:
    def test_close_resets_the_device_and_releases_the_port(self, api):
        device, serial = api

        device.close()

        assert serial.writes == [b"\x20"]             # RESET
        assert serial.closed is True

    def test_closing_twice_does_not_reset_twice(self, api):
        device, serial = api

        device.close()
        device.close()

        assert serial.writes == [b"\x20"]

    def test_the_context_manager_closes_on_exit(self, api):
        device, serial = api

        with device as entered:
            assert entered is device
            assert serial.closed is False

        assert serial.writes == [b"\x20"]
        assert serial.closed is True

    def test_the_port_is_released_even_if_the_reset_cannot_be_sent(self, monkeypatch):
        serial = ExplodingSerial()
        monkeypatch.setattr("ppk2.ppk2.EfficientSerial", lambda port, **kwargs: serial)
        device = PPK2_API("/dev/ttyFAKE")

        device.close()

        assert serial.closed is True

    def test_del_resets_the_device_and_closes_the_port(self, api):
        device, serial = api

        device.__del__()

        assert serial.writes == [b"\x20"]             # RESET
        assert serial.closed is True

    def test_del_closes_the_port_even_if_the_reset_cannot_be_sent(self, monkeypatch):
        serial = ExplodingSerial()
        monkeypatch.setattr("ppk2.ppk2.EfficientSerial", lambda port, **kwargs: serial)
        device = PPK2_API("/dev/ttyFAKE")

        device.__del__()

        # The write failure is swallowed by _write_serial, so the close still runs.
        assert serial.closed is True
