# halos-ect

Borrowed parser for the Samsung Exynos Characteristic Table. Take a
stable snapshot of the bootloader's reserved memory and pass the slice
to `Ect::new`. Each lookup validates offsets against its enclosing
directory and checks dimensions before exposing the selected record.
No allocation or hardware mapping is involved.

## Coverage

The [binary reader](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/ect_parser.c) and
[format declarations](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/soc/google/ect_parser.h) define the thirteen supported blocks.

| Block | Reader |
| --- | --- |
| DVFS, GEN | Clock names or SFR addresses, levels, settings and [MINMAX overrides](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/vclk.c) |
| ASV, MARGIN, RCC | Voltage versions, enable bits, group offsets and correction codes |
| PLL, MINLOCK | Ratio fields and dependency floors |
| THERMAL, PIDTM, MR4 | Temperature bands, named parameters and memory response |
| TIMING, NEWTIME | 32- and 64-bit keys and parameters |
| BIN | Bounded binary payloads |

## Verification

T1 exercises directory order, revisions, dimensions, packed and expanded
voltages, duplicate keys, malformed strings and arbitrary record data.
An independent run compared selected fields of 130,000 synthetic block
images with the compiled LineageOS parsers, 10,000 per block type.
T3 checks name padding, span arithmetic, cursors, array addressing and
directory boundaries. There is no firmware image in this crate.
The caller authenticates the image and selects the silicon revision,
voltage bin and thermal policy. No hardware calibration has been tested.
