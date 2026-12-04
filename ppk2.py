"""
PPK2 serial driver.

Derived from ppk2-api-python by Institute IRNAS
(https://github.com/IRNAS/ppk2-api-python), licensed under GPL-2.0. See LICENSE
and README.md for the provenance and the modifications made here; the consuming
project restates the same obligations in its THIRD_PARTY_NOTICES.md and
ACKNOWLEDGEMENTS.md.

Modified by Yacine Zemali (ICube Laboratory) since March 2025. README.md lists
the changes by month, and this repository's Git history holds each change with
its date.

Upstream note from the original file:
    This python API is written for use with the Nordic Semiconductor's Power
    Profiler Kit II (PPK 2). The PPK2 uses Serial communication. The official
    nRF Connect Power Profiler was used as a reference:
    https://github.com/NordicSemiconductor/pc-nrfconnect-ppk
"""

import logging
import os
import struct
import time

import serial
import serial.tools.list_ports

# Calibration terms of the ADC formula, in the order get_adc_result consumes them.
MODIFIER_KEYS = ("O", "R", "GS", "GI", "S", "I", "UG")
# Number of measurement ranges the device reports calibration for.
RANGE_COUNT = 5
# Metadata entries that are single values rather than one value per range.
SCALAR_MODIFIER_KEYS = ("Calibrated", "HW", "IA")

# The PPK2 always speaks at this rate, whatever the caller asks for.
SERIAL_BAUDRATE = 115200
# Bytes requested per sampling read; 1024 is 256 whole samples.
SERIAL_READ_SIZE = 1024
# Upper bound on a single readline() read, so a flooded port cannot make it
# allocate without limit.
READLINE_MAX_READ = 2048


class EfficientSerial(serial.Serial):
    """``serial.Serial`` with a buffered ``readline`` that reads in larger chunks.

    Kept for callers that read the device's ASCII output line by line; the driver
    itself frames the metadata in :meth:`PPK2_API._read_metadata` instead.
    """

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        # Per instance: a class attribute would be shared by every open port,
        # and readline mutates it in place.
        self.buffer = bytearray()

    # The buffering follows the serial.Serial subclass eccentricOrange posted in
    # pyserial issue #216, itself built on skoehler's ReadLine class there:
    # https://github.com/pyserial/pyserial/issues/216
    def readline(self) -> bytes:
        newline = self.buffer.find(b"\n")
        if newline >= 0:
            line = self.buffer[:newline + 1]
            self.buffer = self.buffer[newline + 1:]
            return line
        while True:
            # Never ask for 0 bytes (that would spin), never for more than
            # READLINE_MAX_READ.
            chunk = self.read(max(1, min(READLINE_MAX_READ, self.in_waiting)))
            newline = chunk.find(b"\n")
            if newline >= 0:
                line = self.buffer + chunk[:newline + 1]
                self.buffer[0:] = chunk[newline + 1:]
                return line
            self.buffer.extend(chunk)


class PPK2Error(Exception):
    """Base class for every error this driver raises."""


class PPK2ConfigurationError(PPK2Error):
    """The device was asked to measure before it was fully configured."""


class PPK2_Command:
    """Serial command opcodes.

    Upstream names, kept as-is so the opcodes stay comparable with the reference
    implementation. Values that follow an opcode as its argument live in
    :class:`PPK2_Argument`, not here.
    """
    NO_OP = 0x00
    TRIGGER_SET = 0x01
    AVG_NUM_SET = 0x02          # not implemented in the device firmware
    TRIGGER_WINDOW_SET = 0x03
    TRIGGER_INTERVAL_SET = 0x04
    TRIGGER_SINGLE_SET = 0x05
    AVERAGE_START = 0x06
    AVERAGE_STOP = 0x07
    RANGE_SET = 0x08
    LCD_SET = 0x09
    TRIGGER_STOP = 0x0a
    DEVICE_RUNNING_SET = 0x0c
    REGULATOR_SET = 0x0d
    SWITCH_POINT_DOWN = 0x0e
    SWITCH_POINT_UP = 0x0f
    # 0x11 carries both meanings upstream; only the power-mode one is used here.
    TRIGGER_EXT_TOGGLE = 0x11
    SET_POWER_MODE = 0x11
    RES_USER_SET = 0x12
    SPIKE_FILTERING_ON = 0x15
    SPIKE_FILTERING_OFF = 0x16
    GET_META_DATA = 0x19
    RESET = 0x20
    SET_USER_GAINS = 0x25


class PPK2_Argument:
    """Argument bytes sent after a command opcode."""
    DUT_POWER_OFF = 0x00
    DUT_POWER_ON = 0x01
    POWER_MODE_AMPERE = 0x01
    POWER_MODE_SOURCE = 0x02


class PPK2_Modes:
    """PPK2 measurement modes."""
    AMPERE_MODE = "AMPERE_MODE"
    SOURCE_MODE = "SOURCE_MODE"


class PPK2_API:
    def __init__(self, port: str, **kwargs) -> None:
        """
        port - port where the PPK2 is connected
        **kwargs - keyword arguments passed to the pySerial constructor
        """
        self.ser = None
        self.ser = EfficientSerial(port, **kwargs)
        self.ser.baudrate = SERIAL_BAUDRATE

        self.modifiers = {
            "Calibrated": None,
            "R": {"0": 1031.64, "1": 101.65, "2": 10.15, "3": 0.94, "4": 0.043},
            "GS": {"0": 1, "1": 1, "2": 1, "3": 1, "4": 1},
            "GI": {"0": 1, "1": 1, "2": 1, "3": 1, "4": 1},
            "O": {"0": 0, "1": 0, "2": 0, "3": 0, "4": 0},
            "S": {"0": 0, "1": 0, "2": 0, "3": 0, "4": 0},
            "I": {"0": 0, "1": 0, "2": 0, "3": 0, "4": 0},
            "UG": {"0": 1, "1": 1, "2": 1, "3": 1, "4": 1},
            "HW": None,
            "IA": None
        }

        self.vdd_low = 800
        self.vdd_high = 5000
        self.current_vdd = None

        self.adc_mult = 1.8 / 163840

        self.MEAS_ADC = self._generate_mask(14, 0)
        self.MEAS_RANGE = self._generate_mask(3, 14)
        self.MEAS_LOGIC = self._generate_mask(8, 24)

        self.mode = None

        # Spike-filtering / rolling-average state.
        self.rolling_avg = None
        self.rolling_avg4 = None
        self.prev_range = None
        self.consecutive_range_samples = 0
        self.spike_filter_alpha = 0.18
        self.spike_filter_alpha5 = 0.06
        self.spike_filter_samples = 3
        self.after_spike = 0

        # Leftover bytes from the previous read (one analog sample is 4 bytes).
        self.remainder = {"sequence": b'', "len": 0}

    def close(self) -> None:
        """Reset the device and release the serial port.

        Idempotent: calling it twice, or after the instance has been used as a
        context manager, is a no-op. Prefer this (or the ``with`` form) to
        relying on ``__del__``: finalization is not guaranteed to run, and the
        port is opened exclusively, so a leaked handle blocks the next run.
        """
        if self.ser is None:
            return
        try:
            self._write_serial((PPK2_Command.RESET,))
        finally:
            self.ser.close()
            self.ser = None

    def __enter__(self) -> "PPK2_API":
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def __del__(self) -> None:
        """Close the port if the caller never did."""
        try:
            self.close()
        except Exception as e:
            # Finalization must not raise, whatever state the object is in.
            logging.error(f"An error occurred while closing ppk2_api: {e}")

    def _pack_struct(self, cmd_tuple: tuple[int, ...]) -> bytes:
        """Return the command tuple packed as bytes."""
        return struct.pack("B" * len(cmd_tuple), *cmd_tuple)

    def _write_serial(self, cmd_tuple: tuple[int, ...]) -> None:
        """Write command bytes to the serial port.

        A failed write is logged and swallowed: the PPK2 acknowledges nothing, so
        there is no state to recover here, and raising would abort teardown paths
        (``close``) that must keep going. ``serial.SerialException`` derives from
        ``OSError``, so both are covered.
        """
        try:
            cmd_packed = self._pack_struct(cmd_tuple)
            self.ser.write(cmd_packed)
        except OSError as e:
            logging.error(f"An error occurred when writing to serial port: {e}")

    def _twos_comp(self, val: int) -> int:
        """Compute the two's complement of a 32-bit value."""
        if (val & (1 << (32 - 1))) != 0:
            val = val - (1 << 32)  # compute negative value
        return val

    def _convert_source_voltage(self, millivolts: int) -> tuple[int, int]:
        """Convert a source voltage (mV) to the two REGULATOR_SET command bytes.

        800 mV is the lowest setting -> (3, 32); the values then increase linearly.
        """
        # Clamp to the supported range [vdd_low, vdd_high].
        if millivolts < self.vdd_low:
            millivolts = self.vdd_low
        if millivolts > self.vdd_high:
            millivolts = self.vdd_high

        offset = 32
        # Difference to the 800 mV baseline (plus the device's initial offset).
        diff_to_baseline = millivolts - self.vdd_low + offset
        base_byte1 = 3
        # The device's own baseline for this byte is 32; it is carried by
        # diff_to_baseline above instead, so the base starts at 0 here.
        base_byte2 = 0

        # Number of times the first command byte must be increased.
        ratio = int(diff_to_baseline / 256)
        remainder = diff_to_baseline % 256  # remainder goes into the second byte

        byte1 = base_byte1 + ratio
        byte2 = base_byte2 + remainder
        return byte1, byte2

    def _read_metadata(self, timeout: float = 2.0) -> str | None:
        """Read device metadata.

        The metadata is terminated by an "END" marker but, on slower USB CDC
        links (e.g. a Raspberry Pi), it arrives in several reads. Accumulate the
        bytes across reads until "END" is seen or the timeout elapses, rather
        than expecting the whole payload in a single read. Decode tolerantly so
        stray non-UTF8 bytes (binary samples left from a previous session) do
        not break the metadata read.
        """
        buffer = ""
        deadline = time.time() + timeout
        while time.time() < deadline:
            waiting = self.ser.in_waiting
            if waiting:
                buffer += self.ser.read(waiting).decode("utf-8", errors="ignore")
                if "END" in buffer:
                    return buffer
            else:
                time.sleep(0.02)

        return buffer if "END" in buffer else None

    def _parse_metadata(self, metadata: str | None) -> bool | None:
        """Parse the metadata string and store the values into ``self.modifiers``.

        Returns ``True`` once the payload has been applied, ``None`` if nothing
        was read or a value could not be converted - in which case the port is
        probably not a PPK2 and the defaults installed by ``__init__`` stay in
        place. Rows the device does not send are left at their default, and rows
        that name nothing known are ignored.
        """
        if metadata is None:
            return None

        entries = {}
        for row in metadata.split("\n"):
            name, separator, value = row.partition(": ")
            if separator:
                entries[name] = value

        try:
            for key in SCALAR_MODIFIER_KEYS:
                if key in entries:
                    self.modifiers[key] = entries[key]

            for key in MODIFIER_KEYS:
                for index in range(RANGE_COUNT):
                    raw = entries.get(f"{key}{index}")
                    if raw is None:
                        continue
                    value = float(raw)
                    # Some PPK2s report a null resistance; the default is a
                    # better guess than a division by zero. This does not fix a
                    # wrong calibration, it only rejects an impossible one.
                    if key == "R" and value == 0:
                        continue
                    self.modifiers[key][str(index)] = value
            return True
        except ValueError:
            return None

    def _generate_mask(self, bits: int, pos: int) -> dict:
        """Build a {mask, pos} entry extracting ``bits`` bits starting at ``pos``."""
        mask = ((2 ** bits - 1) << pos)
        mask = self._twos_comp(mask)
        return {"mask": mask, "pos": pos}

    def _decode_context(self) -> tuple:
        """Bind everything the per-sample decode needs, once per buffer.

        ``_handle_raw_data`` and ``get_adc_result`` run once per raw sample, i.e.
        100 000 times per second of acquisition, and most of their time went into
        re-reading the same immutable values out of ``self.MEAS_*`` and
        ``self.modifiers`` (two dict lookups per calibration term, seven terms
        per sample). Reading them once per buffer instead removes that work
        without touching the arithmetic.

        Bound per call rather than cached on the instance on purpose:
        ``self.modifiers`` is rewritten by ``get_modifiers`` and ``self.MEAS_*``
        by ``__init__``, and a cache would have to be invalidated by both. Here
        they remain the single source of truth, re-read for every buffer.
        """
        return (
            self.MEAS_ADC["mask"], self.MEAS_ADC["pos"],
            self.MEAS_RANGE["mask"], self.MEAS_RANGE["pos"],
            self.MEAS_LOGIC["mask"], self.MEAS_LOGIC["pos"],
            self._range_modifiers(),
        )

    def _range_modifiers(self) -> list[tuple]:
        """Calibration terms per measurement range, in the order the ADC formula uses."""
        return [
            tuple(self.modifiers[key][str(index)] for key in MODIFIER_KEYS)
            for index in range(RANGE_COUNT)
        ]

    def _handle_raw_data(self, adc_value: int, context: tuple) -> tuple[float | None, int | None]:
        """Convert a raw 32-bit reading into (analog current, digital bits).

        ``context`` comes from :meth:`_decode_context`. The field extraction is
        the masking described by the ``MEAS_*`` entries, spelled out here so the
        hot loop does not pay for a method call and two dict lookups per field.
        A reading that cannot be decoded is reported as ``(None, None)`` rather
        than raised, so one bad sample does not abort the acquisition.
        """
        adc_mask, adc_pos, range_mask, range_pos, logic_mask, logic_pos, range_modifiers = context
        try:
            # The range field is 3 bits (0-7) but only RANGE_COUNT ranges are
            # calibrated: clamp to the last one. Literal on purpose - this runs
            # once per sample, i.e. 100 000 times per second of acquisition.
            current_measurement_range = min(
                (adc_value & range_mask) >> range_pos, 4)
            adc_result = ((adc_value & adc_mask) >> adc_pos) * 4
            bits = (adc_value & logic_mask) >> logic_pos
            analog_value = self._adc_result(
                current_measurement_range, adc_result, range_modifiers) * 10**6
            return analog_value, bits
        except (IndexError, TypeError) as e:
            # IndexError: the calibration has no entry for this range.
            # TypeError: the source voltage the S term needs is not known yet.
            logging.debug(f"Measurement outside of range: {e}")
            return None, None

    @staticmethod
    def list_devices() -> list[tuple[str, str]]:
        """Return the (port, serial) of each connected PPK2."""
        ports = serial.tools.list_ports.comports()
        if os.name == "nt":
            devices = [
                (port.device, port.serial_number[:8])
                for port in ports
                if port.description.startswith("nRF Connect USB CDC ACM") and port.location.endswith("1")
            ]
        else:
            devices = [
                (port.device, port.serial_number[:8])
                for port in ports
                if port.product == "PPK2" and port.location.endswith("1")
            ]
        return devices

    def get_data(self) -> bytes:
        """Read and return one chunk of raw sampling data."""
        return self.ser.read(SERIAL_READ_SIZE)

    def get_modifiers(self) -> bool | None:
        """Read the calibration metadata from the device and store the modifiers."""
        self._write_serial((PPK2_Command.GET_META_DATA, ))
        metadata = self._read_metadata()
        return self._parse_metadata(metadata)

    def start_measuring(self) -> None:
        """Start continuous measurement."""
        if not self.current_vdd:
            if self.mode == PPK2_Modes.SOURCE_MODE:
                raise PPK2ConfigurationError("Output voltage not set!")
            if self.mode == PPK2_Modes.AMPERE_MODE:
                raise PPK2ConfigurationError("Input voltage not set!")

        self._write_serial((PPK2_Command.AVERAGE_START, ))

    def stop_measuring(self) -> None:
        """Stop continuous measurement."""
        self._write_serial((PPK2_Command.AVERAGE_STOP, ))

    def set_source_voltage(self, millivolts: int) -> None:
        """Set the source voltage (mV) via the REGULATOR_SET command.

        Based on observation only REGULATOR_SET is the command; the other two
        values correspond to the voltage level. 800 mV is the lowest setting,
        encoded as (3, 32); the values then increase linearly.
        """
        byte1, byte2 = self._convert_source_voltage(millivolts)
        self._write_serial((PPK2_Command.REGULATOR_SET, byte1, byte2))
        self.current_vdd = millivolts

    def toggle_DUT_power(self, state: str) -> None:
        """Toggle DUT power based on ``state`` ("ON" / "OFF")."""
        if state == "ON":
            self._write_serial(
                (PPK2_Command.DEVICE_RUNNING_SET, PPK2_Argument.DUT_POWER_ON))

        if state == "OFF":
            self._write_serial(
                (PPK2_Command.DEVICE_RUNNING_SET, PPK2_Argument.DUT_POWER_OFF))

    def use_ampere_meter(self) -> None:
        """Configure the device to use the ampere meter."""
        self.mode = PPK2_Modes.AMPERE_MODE
        self._write_serial((PPK2_Command.SET_POWER_MODE,
                            PPK2_Argument.POWER_MODE_AMPERE))

    def use_source_meter(self) -> None:
        """Configure the device to use the source meter."""
        self.mode = PPK2_Modes.SOURCE_MODE
        self._write_serial((PPK2_Command.SET_POWER_MODE,
                            PPK2_Argument.POWER_MODE_SOURCE))

    def get_adc_result(self, current_range: int, adc_value: int) -> float:
        """Get the result of the ADC conversion (calibrated current, in A).

        Applies the per-range calibration (offset O, resistance R, gains
        GS/GI/UG and the S/I terms) and the spike-filtering rolling average.

        Thin wrapper over :meth:`_adc_result`, which holds the arithmetic; the
        sampling path calls that directly with the calibration terms it already
        bound for the whole buffer. Behaviour here is unchanged.
        """
        return self._adc_result(current_range, adc_value, self._range_modifiers())

    def _adc_result(self, current_range: int, adc_value: int, range_modifiers: list[tuple]) -> float:
        """ADC-to-current conversion for one sample (calibrated current, in A).

        ``range_modifiers`` is :meth:`_range_modifiers`' output, i.e. exactly the
        values that used to be looked up here term by term. The arithmetic below
        is kept exactly as in the upstream driver: same operations, same order,
        same rounding (see ADR 0003 and the golden-master test).
        """
        O, R, GS, GI, S, I, UG = range_modifiers[current_range]
        result_without_gain = (adc_value - O) * (
            self.adc_mult / R)
        adc = UG * (result_without_gain * (GS * result_without_gain + GI) + (
            S * (self.current_vdd / 1000) + I))

        prev_rolling_avg = self.rolling_avg
        prev_rolling_avg4 = self.rolling_avg4

        # spike filtering / rolling average
        if self.rolling_avg is None:
            self.rolling_avg = adc
        else:
            self.rolling_avg = self.spike_filter_alpha * adc + (1 - self.spike_filter_alpha) * self.rolling_avg

        if self.rolling_avg4 is None:
            self.rolling_avg4 = adc
        else:
            self.rolling_avg4 = self.spike_filter_alpha5 * adc + (1 - self.spike_filter_alpha5) * self.rolling_avg4

        if self.prev_range is None:
            self.prev_range = current_range

        if self.prev_range != current_range or self.after_spike > 0:
            if self.prev_range != current_range:
                self.consecutive_range_samples = 0
                self.after_spike = self.spike_filter_samples
            else:
                self.consecutive_range_samples += 1

            # Range 4 (the highest) uses the slower rolling average. Compared as
            # an int: current_range is no longer stringified for the modifier
            # lookup, so this must match the int the caller passes.
            if current_range == 4:
                if self.consecutive_range_samples < 2:
                    self.rolling_avg = prev_rolling_avg
                    self.rolling_avg4 = prev_rolling_avg4
                adc = self.rolling_avg4
            else:
                adc = self.rolling_avg

            self.after_spike -= 1

        self.prev_range = current_range
        return adc

    def digital_channels(self, bits: list[int]) -> list[list[int]]:
        """Split the raw digital words into the two digital channels used here.

        Returns a 2-row matrix (channel 0 and channel 1); each row holds the
        HIGH/LOW value of that channel for every sample. The PPK2 exposes 8
        digital channels but only the first two are used by this project.
        """
        channels = [[], []]
        for sample in bits:
            channels[0].append((sample & 1) >> 0)
            channels[1].append((sample & 2) >> 1)
        return channels

    def get_samples(self, buffer: bytes) -> tuple[list[float], list[int]]:
        """Decode a serial read into (current samples, raw digital words).

        The number of decoded values depends on the delay between serial reads;
        bytes that do not complete a 4-byte sample are carried over to the next
        call via ``self.remainder``.
        """
        sample_size = 4  # one analog value is 4 bytes in size
        offset = self.remainder["len"]
        samples = []
        raw_digital_output = []
        # Bound once for the whole buffer instead of per sample; see
        # _decode_context. Local aliases keep the loop free of attribute lookups.
        context = self._decode_context()
        handle_raw_data = self._handle_raw_data
        append_sample = samples.append
        append_digital = raw_digital_output.append

        first_reading = (
            self.remainder["sequence"] + buffer[0:sample_size - offset])[:sample_size]
        raw_adc = int.from_bytes(first_reading, byteorder="little", signed=False)
        measurement, bits = handle_raw_data(raw_adc, context)
        if measurement is not None:
            append_sample(measurement)
        if bits is not None:
            append_digital(bits)

        offset = sample_size - offset
        last_offset = len(buffer) - sample_size

        while offset <= last_offset:
            raw_adc = int.from_bytes(
                buffer[offset:offset + sample_size], byteorder="little", signed=False)
            offset += sample_size
            measurement, bits = handle_raw_data(raw_adc, context)
            if measurement is not None:
                append_sample(measurement)
            if bits is not None:
                append_digital(bits)

        self.remainder["sequence"] = buffer[offset:len(buffer)]
        self.remainder["len"] = len(buffer) - offset

        return samples, raw_digital_output
