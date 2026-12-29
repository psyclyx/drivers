# halos-afbc

Calculate packed AFBC v1.2 storage for the display writeback and fetch
paths. The caller supplies stored dimensions in pixels, storage class
and superblock shape. The returned byte counts include the last partial
row and column. Each block has a 16-byte header. The body starts on the
next 128-byte boundary. Its reservation covers the worst case for the
selected storage class.

| Storage | Bytes per block |
| --- | ---: |
| 8-bit 4:2:0 | 384 |
| P010, 8-bit 4:2:2, 16-bit RGB | 512 |
| P210 | 640 |
| 32-bit RGB | 1024 |

The formulas follow
[videodev2_exynos_media.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/uapi/linux/videodev2_exynos_media.h)
and the AFBC v1.2 branches of
[g2d_command.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/gpu/exynos/g2d/g2d_command.c).
The extra-wide block selector is also defined in CAL 9865
`regs-dpp.h`. Producers and consumers have distinct supported shapes
and pixel formats. Supply a trusted producer with matching packing and
preserve the complete mapping through the last fetch. Tiled headers,
independent planes, other body alignment rules, header contents and
pixel decompression remain outside this allocation calculation.

Three native tests include an independent 128-bit size calculation.
Two Kani harnesses check grid rounding and allocation bounds.
The WASI example compares eight-bit and ten-bit 4:2:0 sizing.
An external comparison against the Linux macros matched all 463,682
extents for 32×8 superblocks at both bit depths. The Criterion target
builds the layout entry point.
