# halos-sbwc

Checked Samsung SBWC and SBWCL allocation geometry for camera, display,
blit and codec engines. The library works on value types and device
addresses. Hardware owns compression and decompression. The consumer
selects dimensions, chroma order, color interpretation and DMA alignment.

## Storage

A 32 by 4 block of eight-bit samples occupies 128 bytes in lossless
mode. Ten-bit samples use 160 or 192 bytes according to the block
alignment. A fixed-rate stream uses 64, 96 or 128 bytes with the
valid percentages checked by `Format::lossy`. SBWCL v2.7 uses natural block rows, a 64, 96 or 128 byte payload budget and a 64-byte guard after each header. A lossless header has
one nibble per block, rounded to bytes before 16-byte pitch alignment.

`Layout::new` accepts luma height padding, 4:2:0 or 4:2:2 sampling,
and a trailer policy. `Layout::video` selects eight-line height
alignment for lossless ten-bit 64-byte blocks and sixteen lines for
the other legacy media layouts. Guarded storage includes 64 bytes per
payload plus extra space for lossless headers. `Padding::Reserve10`
reproduces the legacy camera allocation that can also contain a
linear sixteen-bit plane. Tight storage starts the header immediately
after the compressed block rows.

Plan each plane before allocation. `Plane::regions` splits one
component mapping into data and header, while `Layout::packed` handles
a single contiguous pair. `Layout::covers` checks component-wise
compatibility, including active trailer offsets. A shared allocation
also needs the same chroma start address. Compare actual device
regions if one side has extra allocation or firmware padding.

## References and verification

Sources include the supplied Google Linux `videodev2_exynos_media.h`
and `exynos_drm_format.h`, Samsung
[videodev2_exynos_camera.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/include/videodev2_exynos_camera.h),
[videodev2_exynos_media.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/scaler/videodev2_exynos_media.h),
[is-hw-common-dma.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-common-dma.c).
The explicit alignments allow one producer to check another engine's
view without assuming all Samsung media IPs share a packing.

`scripts/check.sh -p sbwc` covers nine native tests and seven Kani
harnesses. Miri passed all tests. A separate comparison compiled
the Google and Samsung header macros for 663,320 combinations of
dimensions, bit depths and rates. Every pitch, payload extent and
header extent matched. Device validation remains outstanding.
