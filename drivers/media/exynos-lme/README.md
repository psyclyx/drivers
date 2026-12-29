# halos-exynos-lme

Samsung LME 2.1 local motion estimation. The driver targets register ID
`0x02010000`, four COREX shadow sets and one direct window. Its 16 event
flags also describe the Google LWIS LME interrupt bank. Verify hardware
ID and the DMA aperture before using the controller. The interrupt names
alone establish no compatibility for the rest of the IP.

## Operation

1. Map the full `0xa000`-byte aperture and supply up to 64 pinned,
   disjoint DMA mappings within the 32-bit bus address space. Bind
   `Resources` for register access, the post-reset DMA grant and release.
   Platform code supplies actual power, clocks, monitor calls and routes.
   Use `Config::LINUX` or select a bank, CRC seed and poll limits.
2. `start` waits for exclusive idle, disables interrupts, resets the IP,
   requests the DMA grant and initializes multiset COREX shadow copies.
   Keep all mappings stable until teardown.
3. Fill the previous and current Y8 planes. Use `Order::Reprocess` to
   reverse cache roles. A fresh `Job` starts a temporal sequence. Mark
   `first` again after reset or a geometry change. Keep both history
   allocations and their order unchanged across dependent frames.
4. `submit` binds the two inputs, vectors, optional SAD and rotating
   history pair before touching registers. It programs cache gains and
   pitch, motion search and metric weights, DMA arbitration, packing,
   FIFO, direction and base-address rotation. The address checks and
   cache maintenance precede the queue doorbell. A single ticket leases
   all referenced buffers until a matching frame end or confirmed reset.
   Both inputs may share a mapping. Writers require separate mappings.
5. Retire through `wait`, `poll` or the split `irq_handle` and `on_irq`
   path. The active set and wrapping frame counter must match. A
   simultaneous fatal event wins over frame end. Consume vectors with
   `Layout::vector_offset` and `Vector::from_bytes`.
6. A cancelled wait or deadline keeps the job pending. Use `recover`
   to restart a stalled engine or `stop` to reset and release resources.
   After removal, establish independent DMA isolation before `isolated`.
   Only then or after a successful stop should the caller reclaim DMA
   objects via `into_buffers`.

## Geometry

`Layout::new` validates the 11-bit cache fields for images from 16 to
2047 pixels per dimension. Follow any narrower system limits. For
example the referenced Linux camera chain reserves internal storage
for 1664 × 1248. Plane bases require 16-byte alignment.

| Surface | Active row bytes | Rows |
| --- | --- | --- |
| Luma | Width rounded up to 16 | Height |
| Motion | 4 × ceil(width / 8) | ceil(height / 4) |
| Sum of absolute differences | 2 × ceil(width / 8) | ceil(height / 4) |
| Each history plane | 2 × ceil(width / 16) | ceil(height / 16) |

The history allocation reserves 32-byte aligned rows. Hardware uses
the active pitch to locate the final row for reverse scans. Motion
records contain two little-endian signed 16-bit lanes. Applications
supply their own normalization and coordinate conventions.
`Tuning::V21` follows the 2.1 Linux search defaults. `Tuning::V220`
provides an alternate metric selection only. Full 2.20 silicon,
compressed input, private IQ programs, multi-frame queuing and
higher-level image stabilization remain outside this driver.

## Sources and verification

| [T1 properties](tests/layout.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Surface extents and vector encoding | Frame completion and DMA faults | Vector indexing and aperture limits |

Samsung's Linux driver describes the COREX offsets, field layouts,
DMA client setup, first-frame handling and temporal allocation in
[is-hw-api-lme-v2_0.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-lme-v2_0.h),
[is-hw-api-lme-v2_1.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-lme-v2_1.c),
[is-hw-api-lme-v2_20.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-lme-v2_20.c),
[is-hw-lme-v2.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/include/is-hw-lme-v2.h),
[is-hw-lme-v2.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-lme-v2.c),
[is-sfr-lme-v2_1.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-lme-v2_1.h),
[pablo-hw-api-lme-v2_20-kunit-test.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/testing/kunit/hardware/pablo-hw-api-lme-v2_20-kunit-test.c),
[punit-hw-lme-test.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/testing/self/punit-hw-lme-test.c),
[is-hw-common-dma.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/include/is-hw-common-dma.h),
[is-hw-chain.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-hw-chain.h).
Google's [LWIS LME bank](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/lwis/platform/zuma/lme.h)
lists the corresponding events. A host-side comparison against the
2.1 C programming functions and SFR fields covered 4096 combinations
of dimensions, shadow sets, SAD enable and first-frame flags. All
403,456 compared register values matched.

The independent model decodes the live register image, fetches luma
through the simulated bus and searches integer displacements per 8 × 4
tile. It combines census mismatch, thresholded absolute difference,
SAD and zero-mean SAD. Ties prefer the 16 × 16 motion history seed and
then the smallest displacement. It writes signed pixel shifts,
residuals and alternating forward and reverse history rows. Model
radius and work limits bound host cost. The matching algorithm and
latency are approximations. Exact hardware subpixel precision and
scene-dependent behavior require silicon validation.

- Tests cover translated and reversed images, partial tiles, motion
  history, all four sets, raw residuals, counter rollover, DMA leases,
  cancellation, recovery, removal at 229 access boundaries and
  simulated [MCSC](../exynos-mcsc) to LME DMA handoff without CPU copies.
- Six Kani harnesses check geometry, indexing, signed lane decoding,
  bank and interrupt fields, arbitration slots and tuning constraints.
- The debug `Send` futures for start, wait, recover, stop and isolated
  measure 496, 240, 488, 496 and 176 bytes on the host test backend.
  The WASI example is `exynos_lme_wasm_demo`. The Criterion target
  measures surface planning and row unpacking.
