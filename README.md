# ppk2-api-python (fork)

A Python serial driver for the Nordic Semiconductor **Power Profiler Kit II (PPK2)**.

This repository is a **fork / derivative work** of
[IRNAS/ppk2-api-python](https://github.com/IRNAS/ppk2-api-python) by **Institute
IRNAS**, licensed under the **GNU General Public License v2.0 (GPL-2.0)**.

It is maintained as a separate component and consumed as a git submodule by the
energy-monitoring project it was developed for.

## License

GPL-2.0. See [LICENSE](LICENSE) for the full text. The copyleft terms of GPL-2.0
apply to this code and to derivative works of it. Upstream states "GPL V2"
without the "or any later version" option, so this fork is under version 2
only.

> "IRNAS" is the name and mark of Institute IRNAS and is referenced here only to
> attribute the original work, not to imply any endorsement.

## Provenance and modifications

Derived from the upstream `src/ppk2_api/ppk2_api.py`, as on upstream `master`
in early 2025 (commit `a686f1c`). Modified by Yacine Zemali (ICube Laboratory)
since March 2025. This repository's Git history holds each change with its
date: the upstream history, then the revisions of the file made for the
consuming project before this repository existed, then this repository's
commits. The changes by month:

- 2025-03: removed the `PPK_Fetch` (threading) and `PPK2_MP` (multiprocessing)
  classes, since the consuming project implements its own multiprocessing
  acquisition pipeline; added an `EfficientSerial` helper class; adjusted the
  serial read and buffer sizes; 115200 baud; `digital_channels()` reduced from
  8 channels to the 2 channels used here.
- 2025-07: removed a debug log of every read.
- 2026-06: an out-of-range measurement logged at debug level instead of
  printed; `_read_metadata()` decodes tolerantly (non-UTF-8 bytes ignored) and
  accumulates the decoded reads until the `END` marker or a 2 s deadline
  (robust metadata read on slower USB CDC links); the attribution notice; the
  driver moved into this repository; dead code removed and type annotations
  modernized (PEP 585 built-in generics, `X | None`); `get_samples()`'s
  argument renamed from `buf` to `buffer`.
- 2026-07: the decode constants bound once per buffer instead of per sample,
  with the same arithmetic; the calibration lookup indexed by the integer
  range; the sample stream computes the current without calling
  `get_adc_result()` (a subclass's override no longer reaches it).
- 2026-08: the driver's own test suite; each `EfficientSerial` gets its own
  readline buffer; `close()` and context-manager support, so the port is
  released deterministically instead of at finalization time; the broad
  `except` clauses narrowed to the errors they handle; `start_measuring()`
  raises `PPK2ConfigurationError` (a `PPK2Error`) instead of a bare
  `Exception` when the voltage is not set; `_parse_metadata()` returns `None`
  at a malformed value of a known key and skips unknown keys;
  `set_source_voltage()`'s argument renamed from `mV` to `millivolts`; the
  command arguments in `PPK2_Argument`; explicit package exports; the pyserial
  dependency declared.
- 2026-11 and 2026-12: the dated modification notice and this list; a ruff
  configuration.

The ADC-to-current conversion (`get_adc_result`), source-voltage conversion
(`_convert_source_voltage`) and most low-level helpers are functionally unchanged
from the upstream code.

## Requirements

Python >= 3.12 and `pyserial` (see `requirements.txt`). The package is not
published: it is consumed as a git submodule and imported from the directory
above it.

## Usage

```python
from ppk2 import PPK2_API

port, serial_number = PPK2_API.list_devices()[0]
with PPK2_API(port, timeout=1, write_timeout=1, exclusive=True) as device:
    device.get_modifiers()
    device.use_ampere_meter()
    ...
```

When used as a git submodule mounted at `ppk2/` in the consuming repository, the
package is importable as `ppk2`.
