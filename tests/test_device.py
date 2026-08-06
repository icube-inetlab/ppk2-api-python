"""Tests against a real PPK2 over USB (opt-in tier, ``--run-ppk2``).

Requirements: a PPK2 connected over USB, and a DUT wired on its output.

Two groups, because a bench whose DUT has its own power supply must never see
source mode (sourcing into an already-powered DUT can damage hardware):

* :class:`TestSampling` runs in **ampere-meter mode**, exactly as the
  application configures it, and asserts the decode (yield, alignment, digital
  channels) without assuming any particular current. Safe on every bench.
* :class:`TestSourceModeSampling` drives the device in **source mode at
  3300 mV** and asserts a real current, so the DUT must be powered by the PPK2
  itself (an LED with a ~150 Ohm series resistor is enough). Deselect it on an
  ampere-only bench with ``-k "not source_mode"``.

The connection is class-scoped on purpose: re-opening the port per test races
with ``PPK2_API.__del__`` (which resets the device) and yields "multiple access
on port" errors.
"""

import math
import subprocess
import time
from statistics import median

import pytest

from ppk2 import PPK2_API, PPK2_Modes

pytestmark = pytest.mark.ppk2

# One analog sample is 4 bytes and get_data reads 1024 of them at a time.
SAMPLES_PER_READ = 1024 // 4


def _wait_for_ppk2(timeout=8.0):
    """Return the PPK2 port, waiting for USB re-enumeration after a reset.

    ``PPK2_API.__del__`` issues a RESET that makes the device re-enumerate, so
    right after a previous session it may briefly disappear from the bus.
    """
    deadline = time.time() + timeout
    while time.time() < deadline:
        devices = PPK2_API.list_devices()
        if devices:
            return devices[0][0]
        time.sleep(0.2)
    return None


@pytest.fixture(scope="class")
def device():
    port = _wait_for_ppk2()
    if port is None:
        pytest.skip("no PPK2 detected on USB")
    api = PPK2_API(port, timeout=1, write_timeout=1, exclusive=True)
    # Mirror the line-discipline tweak the application applies. Report a failure
    # here rather than letting it surface as the calibration skip below, which
    # would blame the device for a tty that was never taken out of canonical mode.
    stty = subprocess.run(["stty", "-F", port, "-icanon", "min", "1"],
                          capture_output=True, text=True)
    if stty.returncode != 0:
        api.ser.close()
        pytest.skip(f"could not configure {port}: {stty.stderr.strip()}")

    # The device may still be streaming binary samples from a previous session:
    # stop it, flush stale bytes, then read the ASCII calibration metadata.
    # Retry to ride out the post-reset settling window.
    for _ in range(5):
        try:
            api.stop_measuring()
            time.sleep(0.15)
            api.ser.reset_input_buffer()
            api.get_modifiers()
            if api.modifiers["Calibrated"] is not None:
                break
        except Exception:
            time.sleep(0.2)
    else:
        api.ser.close()
        pytest.skip("PPK2 calibration metadata could not be read")

    try:
        yield api
    finally:
        try:
            api.toggle_DUT_power("OFF")
            api.stop_measuring()
        finally:
            # Close the port deterministically instead of waiting for GC.
            if api.ser:
                api.ser.close()


class TestDiscovery:
    def test_list_devices_reports_a_usable_port_and_serial(self):
        assert _wait_for_ppk2() is not None

        devices = PPK2_API.list_devices()
        for port, serial_number in devices:
            assert port.startswith("/dev/") or port.startswith("COM")
            assert len(serial_number) == 8

    def test_only_one_interface_per_device_is_reported(self):
        if _wait_for_ppk2() is None:
            pytest.skip("no PPK2 detected on USB")

        ports = [port for port, _ in PPK2_API.list_devices()]

        assert len(ports) == len(set(ports))


class TestCalibration:
    def test_metadata_replaces_every_default_modifier(self, device):
        # A partially parsed metadata would leave defaults in place and the
        # currents would be wrong while still looking plausible.
        assert device.modifiers["Calibrated"] is not None
        assert device.modifiers["HW"] is not None

        for index in range(5):
            key = str(index)
            resistance = device.modifiers["R"][key]
            assert resistance > 0, f"R{index} is not a usable resistance"
            assert isinstance(device.modifiers["GS"][key], float)
            assert isinstance(device.modifiers["O"][key], float)

        # The five ranges are ordered from the largest shunt to the smallest.
        resistances = [device.modifiers["R"][str(i)] for i in range(5)]
        assert resistances == sorted(resistances, reverse=True)


class TestSampling:
    """Ampere-meter mode: the decode itself, on any bench."""

    @pytest.fixture
    def ampere_meter(self, device):
        # Same order as the application: the voltage is programmed first, then
        # the mode. Source mode is never enabled here.
        device.set_source_voltage(3300)
        device.use_ampere_meter()
        assert device.mode == PPK2_Modes.AMPERE_MODE
        yield device
        device.stop_measuring()
        time.sleep(0.1)
        device.ser.reset_input_buffer()

    def test_reads_decode_into_aligned_samples_and_digital_channels(self, ampere_meter):
        device = ampere_meter
        device.start_measuring()
        for _ in range(5):          # discard the startup transient
            device.get_samples(device.get_data())

        samples = []
        digital = []
        reads = 0
        for _ in range(10):
            chunk = device.get_data()
            reads += len(chunk)
            chunk_samples, raw_digital = device.get_samples(chunk)
            samples.extend(chunk_samples)
            digital.extend(raw_digital)

        # Every 4-byte word must yield exactly one sample and one digital word.
        assert reads >= 9 * 1024, "the device stopped streaming mid-test"
        assert len(samples) == len(digital)
        assert abs(len(samples) - reads // 4) <= 1     # at most one partial word
        assert all(math.isfinite(value) for value in samples)

        channels = device.digital_channels(digital)
        assert len(channels) == 2
        assert len(channels[0]) == len(samples)
        assert set(channels[0]) <= {0, 1}
        assert set(channels[1]) <= {0, 1}

    def test_stopping_ends_the_stream(self, ampere_meter):
        device = ampere_meter
        device.start_measuring()
        assert len(device.get_data()) > 0

        device.stop_measuring()

        # The samples already in flight still have to drain (the USB CDC link
        # buffers several kB), so the contract is not "silent immediately" but
        # "the stream ends": half a second with nothing arriving at all.
        deadline = time.time() + 3.0
        silent_since = None
        while time.time() < deadline:
            if device.ser.in_waiting:
                device.ser.reset_input_buffer()
                silent_since = None
            elif silent_since is None:
                silent_since = time.time()
            elif time.time() - silent_since >= 0.5:
                return
            time.sleep(0.05)

        pytest.fail("the PPK2 was still streaming 3 s after AVERAGE_STOP")


@pytest.mark.ppk2
class TestSourceModeSampling:
    """Source mode: needs a DUT powered by the PPK2. Never run on a bench whose
    DUT has its own supply."""

    def test_source_mode_sampling_produces_a_calibrated_current(self, device):
        device.set_source_voltage(3300)
        device.use_source_meter()
        assert device.mode == PPK2_Modes.SOURCE_MODE

        # On the RPi/CM4 bench the PPK2's USB CDC link occasionally drops a setup
        # command, leaving the DUT unpowered (~0 current). Retry the power-on and
        # the sampling until a real current is observed.
        samples = []
        digital = []
        med = 0.0
        for _ in range(6):
            device.toggle_DUT_power("ON")
            time.sleep(0.3)          # let the regulator settle before measuring
            device.start_measuring()
            # Discard the first reads: range switching at startup produces
            # transient outliers not representative of the steady-state current.
            for _ in range(5):
                device.get_samples(device.get_data())
            time.sleep(0.1)
            samples = []
            digital = []
            for _ in range(10):
                chunk, raw_digital = device.get_samples(device.get_data())
                samples.extend(chunk)
                digital.extend(raw_digital)
            med = median(samples)
            if med > 100:            # > 0.1 mA: the DUT is drawing current
                break
            device.stop_measuring()

        # Readings are in microamperes. The documented test load (an LED with a
        # ~150 Ohm series resistor at 3300 mV) draws a few mA; assert a positive
        # steady-state current well under the device's ~1 A range, using the
        # median to stay robust to occasional transient outliers.
        assert 100 < med < 1_000_000

        # A partial decode would still yield a plausible median: check the yield
        # of the ten reads too. Every 4-byte word must produce one sample.
        assert len(samples) >= 9 * SAMPLES_PER_READ
        assert len(digital) == len(samples)
        assert all(math.isfinite(value) for value in samples)
