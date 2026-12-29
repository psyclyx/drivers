# halos-mdt

Checked parser for Qualcomm peripheral images. References are
[mdt_loader.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/mdt_loader.c),
[peripheral-loader.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/peripheral-loader.c)
and [the MDT flags](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/soc/qcom/mdt_loader.h).
`mdt_loader.c` of the OnePlus SM8850 tree (Linux 6.12) also finds the hash
record by its flags alone and leaves empty records out when it looks for a
split file. Both are done here.

- Parse the ELF header and program table from caller-owned bytes. The
  implementation reads little-endian ELF32 and ELF64. For complete
  images, `check_sections` verifies the optional section table bounds.
- Select `Relocation::Together` for the MDT loader or `Individual` for
  PIL images with both fixed and relocatable segments. Measure the
  physical window with `layout`.
- Provide the chosen base and one scratch record per load. Select
  embedded data or a split-file table indexed by program number.
  `place` validates the payload sizes, checks address arithmetic and
  sorts physical destinations to reject overlaps. `Plan::entry` is
  available when the image entry is inside a primary segment.
- `metadata` resolves the header and single hash record
  from a packed MDT, an external hash part or an embedded file offset.
  A separate hash part takes precedence if supplied.

The format layer borrows all data. It performs no file lookup, hardware
access or signature validation. Supply physical windows to the PAS driver
and let the secure monitor authenticate the metadata and loaded image.
Extended ELF program counts and big-endian images are unsupported. The
individual relocation path makes no assumption about the physical gap
between a fixed and a relocated load.

Fourteen native and Miri tests cover both classes, mixed destinations,
embedded and split payloads, packed hashes, BSS and malformed bounds.
Five Kani harnesses cover program classification, malformed headers,
program-table extents, split-file lengths and page rounding. Tests use
synthetic images. No device firmware is distributed.
