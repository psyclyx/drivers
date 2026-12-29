# halos-exynos-gdc

Samsung geometric distortion correction for one YUV or mono stream.
The engine reads an input crop, applies a 33 by 33 signed displacement
grid and writes a centered crop or an enlargement up to two times.
A frame uses one queue command. APB and the C-loader share a checked
register program.

## Supported register sets

| Revision | IP_VERSION | Maximum pixels | Image addresses | C-loader | SBWC |
| --- | --- | --- | --- | --- | --- |
| 10.0 EVT0 | `0x10000000` | 16384 × 8192 | 32 bits | Direct only | Lossless 32, 8-bit 50%, 10-bit 60% |
| 10.1 EVT1 | `0x10010000` | 16384 × 12288 | 32 bits | Direct only | Lossless 32, 8-bit 50%, 10-bit 40% |
| 10.1.1 | `0x10010001` | 16384 × 12288 | 32 bits | 32 bits | Same as EVT1 |
| 11.0 | `0x11000000` | 16384 × 12288 | 36 bits | 36 bits | V2.7 quality 32 and 64 |
| 11.20 | `0x11200000` | 16384 × 12288 | 36 bits | 36 bits | V2.7 quality 32 and 64, footprint |

The driver checks the selected version before reset. Input and output are
even, at least 96 × 64. Output coverage must be full. Both frames use
the same chroma subsampling. Supported samples include gray, NV12, NV21,
NV16, NV61, P010, P210 and split S10B with both chroma orders. Block
compression requires NV12 or P010. The two oldest versions also require
whole 32 × 4 blocks. The three IRQ banks follow the published Pablo
registers. A matching interrupt layout does not establish the revision
of another implementation.

## Ownership and delivery

1. Configure power, clocks, reset, security and any virtual link or
   FIFO peer externally. Map one IP window and supply disjoint
   `DmaBuffer` objects to `Controller::new`. Reclaim all objects with
   `into_buffers` after stopping. For C-loader mode pass both the
   buffer and the register base as seen by the command DMA. Use
   `regs::LOADER_BYTES` for all frames or `Job::loader_bytes` to size
   exactly.
2. Use `Format::layout` or `Job::layouts` to validate pitch, sample
   packing and storage size. Plane indices are Y, UV, Y side data,
   UV side data. Contiguous images store each component next to its
   side plane. `Format::pair` derives side locations for two component
   allocations. Explicit `Storage::Split` also accepts independent
   planes. Start addresses and line pitches are 16-byte aligned.
3. Call `start`. Fill idle input via `blit::Engine::buffers`. Select
   bypass, an input-relative grid or an output-relative grid with
   `Warp`. Supply row-major 24-bit registers or their sign extension.
   `Grid::IDENTITY` clears all displacements. `submit` synchronously
   consumes the grid, including when the destination is a VOTF or
   dedicated 11.x output stream. VOTF uses the supplied backing
   allocation and preconfigured peer.
4. Save the returned ticket. Retire with `wait` or `poll`. An interrupt
   handler may instead call `irq_handle().take_irq()` and relay the
   snapshot to `on_irq`. Serialize delivery and flush stale events
   before reusing IDs. Faults take priority over a simultaneous frame
   end. Dropped waits and timeouts keep both leases. A failed
   publication after arming is visible through `pending`.
5. Use `recover` to abort and restart, or `stop` to abort and release.
   A failed reset or removal requires externally confirmed DMA
   quiescence before releasing storage.

## Source references

- Samsung Exynos kernel [10.0 driver](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera-pp/gdc/camerapp-hw-api-gdc-v1000.c)
  and [register declarations](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera-pp/gdc/camerapp-hw-reg-gdc-v1000.h).
- Pablo camera [pablo-gdc-core.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-gdc-core.c),
[pablo-hw-api-gdc.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-api-gdc.h),
[pablo-hw-api-gdc-v1011.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-api-gdc-v1011.c),
[pablo-hw-reg-gdc-v1011.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-reg-gdc-v1011.h),
[pablo-hw-api-gdc-v1100.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-api-gdc-v1100.c),
[pablo-hw-reg-gdc-v1100.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-reg-gdc-v1100.h),
[pablo-hw-api-gdc-v1120.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-api-gdc-v1120.c),
[pablo-hw-reg-gdc-v1120.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-reg-gdc-v1120.h).
- Storage follows Samsung
[videodev2_exynos_media.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/scaler/videodev2_exynos_media.h),
[videodev2_exynos_camera.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/include/videodev2_exynos_camera.h).
  [S10B](../../../spec/s10b) and [SBWC](../../../spec/sbwc) compute
  side-plane geometry. Queue and relative channel references are in [pablo-cmdq](../pablo-cmdq).

## Verification and scope

| [T1 properties](tests/geometry.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Scale, pitch and padding | Warp jobs and queue faults | Grid and compression fields |

`scripts/check.sh -p exynos-gdc` covers 24 native tests and seven
Kani proofs. Fifteen additional Miri runs covered control, geometry
and the clean audit path. A comparison with the unmodified scale functions for
10.1.1, 11.0 and 11.20 matched 300,000 configurations per revision,
36,000,000 bytes in total. The removal sweep covers 2,464 MMIO
accesses across APB and C-loader jobs. Debug futures for start, wait,
recover and stop measure 480, 280, 504 and 504 bytes. The WASI example
`exynos_gdc_wasm_demo` runs a one-pixel shift through a 36-bit loader.

The model decodes live registers, checks all channel mappings and reads
and writes simulated DMA memory. It interpolates signed grid samples
and pixels bilinearly using a configurable fractional precision, Q8 by
default. It captures direct FIFO output in row-major order. The
integration test passes a displaced NV21 frame to the standalone G2D
composer on the same DMA bus. SBWC bypass with matching layouts copies
payloads and headers byte for byte. Other compressed transforms require
a reference codec and report a model fault. The model does not verify
silicon interpolation, chroma filters, VOTF timing or calibrated lens
behavior. Hardware validation, lens tuning and system integration
remain external.
