"""PPK2 serial driver, importable as ``ppk2`` from the directory above it."""

from .ppk2 import (
    MODIFIER_KEYS,
    RANGE_COUNT,
    SCALAR_MODIFIER_KEYS,
    SERIAL_BAUDRATE,
    SERIAL_READ_SIZE,
    EfficientSerial,
    PPK2_API,
    PPK2_Argument,
    PPK2_Command,
    PPK2_Modes,
    PPK2ConfigurationError,
    PPK2Error,
)

__all__ = [
    "MODIFIER_KEYS",
    "RANGE_COUNT",
    "SCALAR_MODIFIER_KEYS",
    "SERIAL_BAUDRATE",
    "SERIAL_READ_SIZE",
    "EfficientSerial",
    "PPK2_API",
    "PPK2_Argument",
    "PPK2_Command",
    "PPK2_Modes",
    "PPK2ConfigurationError",
    "PPK2Error",
]
