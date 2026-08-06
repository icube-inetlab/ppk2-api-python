"""
PPK2 serial driver.

Derived from ppk2-api-python by Institute IRNAS
(https://github.com/IRNAS/ppk2-api-python), licensed under GPL-2.0. See
THIRD_PARTY_NOTICES.md and ACKNOWLEDGEMENTS.md for the provenance, the
modifications made in this project, and the applicable license obligations.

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

    def readline(self) -> bytes:
        newline = self.buffer.find(b"\n")
        if newline >= 0:
            line = self.buffer[:newline + 1]
            self.buffer = self.buffer[newline + 1:]
            return line
        while True:
            # Never ask for 0 bytes (that would spin), never for more than 2048.
            chunk = self.read(max(1, min(2048, self.in_waiting)))
            newline = chunk.find(b"\n")
            if newline >= 0:
                line = self.buffer + chunk[:newline + 1]
                self.buffer[0:] = chunk[newline + 1:]
                return line
            self.buffer.extend(chunk)


# Calibration terms of the ADC formula, in the order get_adc_result consumes them.
MODIFIER_KEYS = ("O", "R", "GS", "GI", "S", "I", "UG")
# Number of measurement ranges the device reports calibration for.
RANGE_COUNT = 5


class PPK2_Command:
    """Serial command opcodes."""
    NO_OP = 0x00
    TRIGGER_SET = 0x01
    AVG_NUM_SET = 0x02  # no-firmware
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
    TRIGGER_EXT_TOGGLE = 0x11
    SET_POWER_MODE = 0x11
    RES_USER_SET = 0x12
    SPIKE_FILTERING_ON = 0x15
    SPIKE_FILTERING_OFF = 0x16
    GET_META_DATA = 0x19
    RESET = 0x20
    SET_USER_GAINS = 0x25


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
        self.ser.baudrate = 115200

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
        """Write command bytes to the serial port."""
        try:
            cmd_packed = self._pack_struct(cmd_tuple)
            self.ser.write(cmd_packed)
        except Exception as e:
            logging.error(f"An error occurred when writing to serial port: {e}")

    def _twos_comp(self, val: int) -> int:
        """Compute the two's complement of a 32-bit value."""
        if (val & (1 << (32 - 1))) != 0:
            val = val - (1 << 32)  # compute negative value
        return val

    def _convert_source_voltage(self, mV: int) -> tuple[int, int]:
        """Convert a source voltage (mV) to the two REGULATOR_SET command bytes.

        800 mV is the lowest setting -> (3, 32); the values then increase linearly.
        """
        # Clamp to the supported range [vdd_low, vdd_high].
        if mV < self.vdd_low:
            mV = self.vdd_low
        if mV > self.vdd_high:
            mV = self.vdd_high

        offset = 32
        # Difference to the 800 mV baseline (plus the device's initial offset).
        diff_to_baseline = mV - self.vdd_low + offset
        base_byte1 = 3
        base_byte2 = 0  # is actually 32 - compensated with the offset above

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

    def _parse_metadata(self, metadata: str) -> bool | None:
        """Parse the metadata string and store the values into ``self.modifiers``."""
        # TODO handle more robustly
        try:
            data_split = [row.split(": ") for row in metadata.split("\n")]

            for key in self.modifiers.keys():
                for data_pair in data_split:
                    if key == data_pair[0]:
                        self.modifiers[key] = data_pair[1]
                    for ind in range(0, 5):
                        if key + str(ind) == data_pair[0]:
                            if "R" in data_pair[0]:
                                # problem on some PPK2s with wrong calibration values - this doesn't fix it
                                if float(data_pair[1]) != 0:
                                    self.modifiers[key][str(ind)] = float(data_pair[1])
                            else:
                                self.modifiers[key][str(ind)] = float(data_pair[1])
            return True
        except Exception:
            # if an exception triggers, the serial port is probably not correct
            return None

    def _generate_mask(self, bits: int, pos: int) -> dict:
        """Build a {mask, pos} entry extracting ``bits`` bits starting at ``pos``."""
        mask = ((2 ** bits - 1) << pos)
        mask = self._twos_comp(mask)
        return {"mask": mask, "pos": pos}

    def _get_masked_value(self, value: int, meas: dict, is_bits: bool = False) -> int:
        """Extract the masked, right-shifted field described by ``meas``."""
        return (value & meas["mask"]) >> meas["pos"]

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
        the same masking ``_get_masked_value`` performs, spelled out here so the
        hot loop does not pay for a method call and two dict lookups per field.
        """
        adc_mask, adc_pos, range_mask, range_pos, logic_mask, logic_pos, range_modifiers = context
        try:
            current_measurement_range = min(
                (adc_value & range_mask) >> range_pos, 4)  # 5 is the number of parameters
            adc_result = ((adc_value & adc_mask) >> adc_pos) * 4
            bits = (adc_value & logic_mask) >> logic_pos
            analog_value = self._adc_result(
                current_measurement_range, adc_result, range_modifiers) * 10**6
            return analog_value, bits
        except Exception as e:
            logging.debug(f"Measurement outside of range: {e}")
            return None, None

    @staticmethod
    def list_devices() -> list[tuple[str, str]]:
        """Return the (port, serial) of each connected PPK2."""
        import serial.tools.list_ports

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
        """Read and return one chunk of raw sampling data (1024 bytes per read)."""
        return self.ser.read(1024)

    def get_modifiers(self) -> bool | None:
        """Read the calibration metadata from the device and store the modifiers."""
        self._write_serial((PPK2_Command.GET_META_DATA, ))
        metadata = self._read_metadata()
        return self._parse_metadata(metadata)

    def start_measuring(self) -> None:
        """Start continuous measurement."""
        if not self.current_vdd:
            if self.mode == PPK2_Modes.SOURCE_MODE:
                raise Exception("Output voltage not set!")
            if self.mode == PPK2_Modes.AMPERE_MODE:
                raise Exception("Input voltage not set!")

        self._write_serial((PPK2_Command.AVERAGE_START, ))

    def stop_measuring(self) -> None:
        """Stop continuous measurement."""
        self._write_serial((PPK2_Command.AVERAGE_STOP, ))

    def set_source_voltage(self, mV: int) -> None:
        """Set the source voltage (mV) via the REGULATOR_SET command.

        Based on observation only REGULATOR_SET is the command; the other two
        values correspond to the voltage level. 800 mV is the lowest setting,
        encoded as (3, 32); the values then increase linearly.
        """
        byte1, byte2 = self._convert_source_voltage(mV)
        self._write_serial((PPK2_Command.REGULATOR_SET, byte1, byte2))
        self.current_vdd = mV

    def toggle_DUT_power(self, state: str) -> None:
        """Toggle DUT power based on ``state`` ("ON" / "OFF")."""
        if state == "ON":
            self._write_serial(
                (PPK2_Command.DEVICE_RUNNING_SET, PPK2_Command.TRIGGER_SET))  # 12,1

        if state == "OFF":
            self._write_serial(
                (PPK2_Command.DEVICE_RUNNING_SET, PPK2_Command.NO_OP))  # 12,0

    def use_ampere_meter(self) -> None:
        """Configure the device to use the ampere meter."""
        self.mode = PPK2_Modes.AMPERE_MODE
        self._write_serial((PPK2_Command.SET_POWER_MODE,
                            PPK2_Command.TRIGGER_SET))  # 17,1

    def use_source_meter(self) -> None:
        """Configure the device to use the source meter."""
        self.mode = PPK2_Modes.SOURCE_MODE
        self._write_serial((PPK2_Command.SET_POWER_MODE,
                            PPK2_Command.AVG_NUM_SET))  # 17,2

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

    def _digital_to_analog(self, sample_bytes: bytes) -> int:
        """Convert the little-endian sample bytes into an unsigned integer."""
        return int.from_bytes(sample_bytes, byteorder="little", signed=False)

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
            self.remainder["sequence"] + buffer[0:sample_size - offset])[:4]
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
