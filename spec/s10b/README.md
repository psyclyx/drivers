# halos-s10b

Samsung split 8+2 storage geometry shared by camera and codec DMA.
A component's eight high bits occupy ordinary byte rows. One
auxiliary byte stores the low bits for four components. Each main plane
has a 256-byte guard. Each auxiliary plane has a 64-byte guard for
single-buffer storage or 256 bytes for separate components.

Use `Layout::new` to compute aligned pitch and padded storage.
`Plane::regions` validates a mapping for one component. `Layout::packed`
returns the four device spans in Y, UV, low Y, low UV order while keeping
each auxiliary span adjacent to its parent in memory. `Layout::bytes`
checks whether both components fit together in a 32-bit byte count.
Drivers check legal frame sizes, choose active stride, program hardware
and own DMA synchronization.

## References and verification

The supplied Google GS Linux `include/uapi/linux/videodev2_exynos_media.h`
and Samsung
[videodev2_exynos_media.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/scaler/videodev2_exynos_media.h)
define these limits and guards. Each header's C macros matched 589,824
generated layouts with widths divisible by four, 14,155,776 bytes per
comparison. For partial groups the low plane follows `S10B_2B_STRIDE`,
rounding up to keep the final samples. Older plane size macros divide
width by four before alignment. Their truncated result can lose those
samples for widths just above a multiple of 64.

Five native tests, also run under Miri, cover alignment boundaries,
allocation variants and mapping arithmetic. Four Kani proofs check
stride coverage, row normalization, guards and interval bounds.
