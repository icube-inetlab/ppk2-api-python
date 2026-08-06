"""Shared fakes and builders for the driver tests.

Nothing here opens a serial port. Two ways to obtain a driver instance:

* :func:`decode_device` builds a decode-only instance with ``object.__new__``
  (``__init__`` opens the port), restoring exactly the attributes the decode
  path reads. Same technique as the parent project's ``golden_support``.
* :func:`connected_device` runs the real ``__init__`` against :class:`FakeSerial`,
  so the constructor and every command path are exercised for real.
"""

from __future__ import annotations

import struct
from collections import deque

from ppk2 import PPK2_API

# Calibration that makes the ADC formula the identity function, so an expected
# current can be written as a literal instead of a copy of the implementation:
#   result_without_gain = (adc_value - 0) * (1.0 / 1.0)      = adc_value
#   adc = 1 * (rwg * (0 * rwg + 1) + (0 * vdd/1000 + 0))     = adc_value
IDENTITY_MODIFIERS = {
    "R": {str(i): 1.0 for i in range(5)},
    "GS": {str(i): 0.0 for i in range(5)},
    "GI": {str(i): 1.0 for i in range(5)},
    "O": {str(i): 0.0 for i in range(5)},
    "S": {str(i): 0.0 for i in range(5)},
    "I": {str(i): 0.0 for i in range(5)},
    "UG": {str(i): 1.0 for i in range(5)},
}

# The identity calibration, except that R is the range index + 1: the very same
# reading then decodes to a different current in each measurement range, which is
# what makes a wrong range lookup visible.
PER_RANGE_MODIFIERS = {
    **{key: dict(ranges) for key, ranges in IDENTITY_MODIFIERS.items()},
    "R": {str(i): float(i + 1) for i in range(5)},
}

# The calibration the device ships with before any metadata is read; the values
# ``__init__`` installs. Used by the frozen-arithmetic tests.
DEFAULT_MODIFIERS = {
    "R": {"0": 1031.64, "1": 101.65, "2": 10.15, "3": 0.94, "4": 0.043},
    "GS": {str(i): 1 for i in range(5)},
    "GI": {str(i): 1 for i in range(5)},
    "O": {str(i): 0 for i in range(5)},
    "S": {str(i): 0 for i in range(5)},
    "I": {str(i): 0 for i in range(5)},
    "UG": {str(i): 1 for i in range(5)},
}


def decode_device(modifiers=None, current_vdd=1000, adc_mult=1.0) -> PPK2_API:
    """Build a decode-only driver instance (no serial port, no ``__init__``)."""
    device = object.__new__(PPK2_API)
    device.modifiers = {key: dict(ranges) for key, ranges
                        in (modifiers or IDENTITY_MODIFIERS).items()}
    device.current_vdd = current_vdd
    device.adc_mult = adc_mult
    device.MEAS_ADC = device._generate_mask(14, 0)
    device.MEAS_RANGE = device._generate_mask(3, 14)
    device.MEAS_LOGIC = device._generate_mask(8, 24)
    device.rolling_avg = None
    device.rolling_avg4 = None
    device.prev_range = None
    device.consecutive_range_samples = 0
    # Powers of two, so the rolling averages stay exactly representable and the
    # expectations can be exact literals rather than approximations.
    device.spike_filter_alpha = 0.5
    device.spike_filter_alpha5 = 0.25
    device.spike_filter_samples = 3
    device.after_spike = 0
    device.remainder = {"sequence": b"", "len": 0}
    device.mode = None
    device.vdd_low = 800
    device.vdd_high = 5000
    return device


def raw_word(adc_field: int, measurement_range: int, digital_bits: int) -> int:
    """Assemble a raw 32-bit reading the way the PPK2 sends it.

    Bits 0-13 carry the ADC value, bits 14-16 the measurement range and bits
    24-31 the eight digital channels.
    """
    return ((adc_field & 0x3FFF)
            | ((measurement_range & 0x7) << 14)
            | ((digital_bits & 0xFF) << 24))


def raw_stream(words) -> bytes:
    """Serialize raw words into the little-endian byte stream the device sends."""
    return b"".join(struct.pack("<I", word) for word in words)


class FakeSerial:
    """Duck-typed stand-in for ``EfficientSerial``.

    ``chunks`` are handed out one ``in_waiting`` batch at a time, which is what
    makes the multi-read metadata path testable. Every write and every requested
    read size is recorded so the tests can assert on the exact bytes exchanged.
    """

    def __init__(self, chunks=(), **kwargs):
        self.init_kwargs = kwargs
        self.writes: list[bytes] = []
        self.read_sizes: list[int] = []
        self.closed = False
        self.baudrate = None
        self._chunks = deque(chunks)
        self._pending = bytearray()

    # -- interface used by PPK2_API ---------------------------------------
    @property
    def in_waiting(self) -> int:
        self._refill()
        return len(self._pending)

    def read(self, size: int) -> bytes:
        self.read_sizes.append(size)
        self._refill()
        data = bytes(self._pending[:size])
        del self._pending[:size]
        return data

    def write(self, data: bytes) -> None:
        self.writes.append(bytes(data))

    def close(self) -> None:
        self.closed = True

    # -- test helpers ------------------------------------------------------
    def _refill(self) -> None:
        if not self._pending and self._chunks:
            self._pending.extend(self._chunks.popleft())


class ExplodingSerial(FakeSerial):
    """Serial port whose writes always fail, to pin the error handling."""

    def write(self, data: bytes) -> None:
        raise OSError("port disconnected")


def connected_device(monkeypatch, chunks=(), **kwargs) -> tuple[PPK2_API, FakeSerial]:
    """Run the real ``__init__`` against a :class:`FakeSerial`."""
    created: list[FakeSerial] = []

    def factory(port, **serial_kwargs):
        fake = FakeSerial(chunks, port=port, **serial_kwargs)
        created.append(fake)
        return fake

    monkeypatch.setattr("ppk2.ppk2.EfficientSerial", factory)
    api = PPK2_API("/dev/ttyFAKE", **kwargs)
    return api, created[0]
