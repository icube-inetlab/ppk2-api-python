# Driver tests

Tests for the PPK2 serial driver, self-contained in this package: no hardware is
needed for the default tier, and no serial port is ever opened.

| Tier | Marker | Enabled by | Requirements |
|------|--------|------------|--------------|
| Pure software (default) | *(none)* | always | none |
| PPK2 | `ppk2` | `--run-ppk2` | a PPK2 over USB + a DUT |

```sh
# from this directory (or its parent, with `pytest ppk2/tests`)
uv run pytest                 # default tier
uv run pytest --run-ppk2      # + the hardware tier
```

## Layout

| File | Covers |
|------|--------|
| `test_bitfields.py` | masks, two's complement, field extraction, `digital_channels`, `_range_modifiers`, `_decode_context` |
| `test_adc_result.py` | the calibration formula, the spike filter and the rolling averages, and the frozen reference values |
| `test_get_samples.py` | `_handle_raw_data`, buffer decoding and the partial-sample carry-over |
| `test_commands.py` | the constructor, the exact command bytes, the mode and start/stop contracts, `__del__` |
| `test_metadata.py` | reading and parsing the calibration metadata, `list_devices` |
| `test_efficient_serial.py` | `EfficientSerial.readline` framing over chunked reads |
| `test_device.py` | the `ppk2` tier: a real device over USB |
| `helpers.py` | the fake serial port and the decode-only device builders |

## Writing tests here

Two conventions make these tests worth their runtime:

* **Expected values are literals.** The calibration used by most tests is chosen
  so the arithmetic is exact in binary floating point (`helpers.IDENTITY_MODIFIERS`,
  and alphas of 0.5 / 0.25), so an expectation can be written and checked by hand
  instead of being a second copy of the formula.
* **Bench safety.** The DUT of a bench may have its own power supply, in which
  case source mode must never be enabled. Only `TestSourceModeSampling` uses it;
  everything else in the hardware tier runs in ampere-meter mode. On such a bench:

  ```sh
  uv run pytest --run-ppk2 -k "not TestSourceModeSampling"
  ```

## Relationship with the parent project

The parent project keeps the tests that need more than the driver:
`tests/test_golden_master.py` replays recorded buffers through `get_samples` and
compares digests against a recorded expectation (ADR 0003). It is the reference
for the measurement core; `TestFrozenArithmetic` here is its local, fixture-free
counterpart and pins the same arithmetic on a handful of readings.

## Known driver behaviour these tests deliberately do not assert

Two defects were found while writing this suite; the tests stay away from them
rather than freezing them in place.

1. **A buffer shorter than one sample desynchronizes `get_samples`.** With an
   empty `remainder`, `get_samples(b"")` emits a spurious sample decoded from no
   bytes at all, and any buffer of 1 to 3 bytes leaves `remainder["len"]`
   negative, which corrupts the *following* call. Reads go through
   `get_data()` (1024 bytes), so this needs a very short USB read to trigger.
2. **`EfficientSerial.buffer` is a class attribute.** Bytes accumulated before a
   newline is found are appended in place, so they leak into the next port
   opened in the same process.
