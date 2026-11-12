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

Derived from the upstream `src/ppk2_api/ppk2_api.py`. Modified by Yacine Zemali
(ICube Laboratory) since March 2025; the date of each change is in the Git
history (this repository's since 2026-06-11, the consuming project's before).
Notable changes relative to the upstream version:

- Removed the `PPK_Fetch` (threading) and `PPK2_MP` (multiprocessing) classes;
  the consuming project implements its own multiprocessing acquisition pipeline.
- Added an `EfficientSerial` helper class.
- `digital_channels()` reduced from 8 channels to the 2 channels used here.
- `_read_metadata()` accumulates bytes until the `END` marker (robust metadata
  read on slower USB CDC links) and decodes tolerantly; `_parse_metadata()`
  rejects a malformed payload instead of relying on a blanket `except`.
- Added `close()` and context-manager support, so the port is released
  deterministically instead of at finalization time.
- Errors are raised as `PPK2Error` subclasses rather than bare `Exception`.
- Type annotations modernized (PEP 585 built-in generics, `X | None`); serial
  read/buffer sizes adjusted; assorted robustness fixes (see the Git history).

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
