# halos-exynos-mcsc

Samsung MCSC 11.0 multichannel image scaling and writeback. The driver
targets IP ID `0x11000000`. The extra-reader event decoder also works
independently with the [Google LWIS](../google-lwis) register interface.
That variant shifts the DMA and filter event fields by one bit and
reserves bit 9 of the auxiliary bank. `Controller::with_compatible_map`
accepts those event positions alongside an exact expected IP identity
when the caller has confirmed 11.0 data registers. The command queue
checks that identity before programming. The additional reader must
remain idle. The published interrupt layout alone does not establish
the remaining register offsets.

## Programming and ownership

1. Enable clocks and the reset domain, supply a mapped IP window and
   up to 64 pinned buffers, and select `Config::LINUX` or provide
   explicit time bounds. An optional disjoint C-loader allocation
   takes the IP's bus-visible register base. `regs::LOADER_BYTES`
   covers a maximum job. `Job::loader_bytes` computes exact space.
   Direct APB mode requires no loader.
2. Call `start`. Describe the 10-bit YUV 4:2:2 or monochrome input
   raster and one to five distinct `Output` ports. Feed the external
   FIFO from an already configured producer, or use the internal
   incremental pattern. Select a source crop, output geometry, format,
   optional color adjustment and mirroring independently per port.
3. Give every output the same count of one to eight storage entries.
   `Job::layouts` indexes results by WDMA channel. Linear planes have
   16-byte aligned pitches. Separate writable surfaces require separate
   mappings. Within a surface, `blit::Storage` supports packed or
   individually mapped planes. `Format::compressed_pair` locates each
   SBWC header after its payload.
4. Submit one frame ID. The driver writes every FRO slot address and
   the complete sub-frame mask, enables only the selected channels and
   retains a single `blit::Ticket`. Use `wait`, `poll` or interrupt
   delivery through `irq_handle` and `on_irq`. The first frame-start
   event leaves all storage leased. Only the final frame-end or a
   confirmed reset releases it.
5. Set `hwfc` on port 3 alone or both of ports 3 and 4 to coordinate
   JPEG writeback. The programmable byte totals exclude pitch padding.
   The consumer must support the requested packing and pitch. With
   [SMFC](../exynos-smfc) arm the codec first, then borrow its camera
   input as the scaler buffer. Stop the producer before retiring the
   codec job. The shared mapping requires compatible I/O address spaces.
6. After cancellation or a transport error, quiesce connected devices
   and `recover` or `stop` before reusing buffers. A removed device
   requires external quiescence. `into_buffers` returns the original
   DMA objects and optional loader.

## Image path

| Operation | Coverage |
| --- | --- |
| Input | 16 to 8192 pixels per line, even 16-bit dimensions, external or generated |
| Scaling | Independent Q20 horizontal and vertical ratios and phases. Up to 25× enlargement, or two reductions up to 16× each on ports 0 to 2 with a 2048-pixel post buffer. A direct ratio of exactly 256 does not fit 28 bits |
| Filters | Nine stored phases, eight horizontal luma taps and four vertical and chroma taps, 11-bit signed coefficients. Per-axis selection uses the MCSC rounded thresholds |
| Color | Brightness, contrast, signed 2×2 chroma matrix and per-component clipping. Separate 4:2:0 decimators. Shared full-range YUV-to-RGB matrix, constant alpha and DMA dither or rounding |
| Linear DMA | 36-bit pointers, luma, four packed 4:2:2 orders, six planar or semiplanar 8-bit YUV orders, NV12/NV21 and NV16/NV61 with packed or high-aligned 10-bit samples, six 32-bit RGB orders |
| Block DMA | Ports 0 and 1 share 9216 pixels of aligned row SRAM. Lossless 32 and 64-byte alignment on NV12, NV21, P010 and reversed P010. Tight 32×4 [SBWC](../../../spec/sbwc) storage |
| Flow control | One or two regions, plane IDs and independent row, image and height counters for eight-bit YUV 4:2:2 or 4:2:0 |

The Linux WDMA format mask excludes the split 8+2 and YUV444 selectors.
The caller supplies any stream routing, bandwidth votes and device
synchronization. This implementation covers full-frame OTF input.
Striped processing, private tuning programs, lossy compression and
compressed 4:2:2 remain outside this path.

## High-frequency reconstruction

1. Use `Detail::new` for two even rasters with the same aspect ratio,
   scaling up by at most 2.5×, up to 8192 pixels per line and 16382
   lines. Bind `detail.bytes()` shared bytes at a 16-byte aligned
   address. Both endpoint IOMMUs must map that allocation.
2. Connect one [C2SERV](../pablo-votf) writer to the reader for one
   token per full-resolution row. Select `Input::recompose` with a
   12-bit weight (unity 1024) and a single frame. Crops refer to the
   reconstructed raster. The controller programs the DJAG prescaler,
   radial bypass, 8-bit linear high-frequency reader, cache policy,
   matching input crop and recomposition gain. Other jobs disable
   those gates and clear the reader's virtual-link enable.
3. Arm the scaler before the producer. `Controller::detail_input`
   lends the exact programmed byte range of the pending ticket once
   to its hardware-coordinated writer. Return the borrow only after
   the producer has quiesced. Keep the backing allocation
   pinned and the service connected until both frames finish or all
   participants quiesce. An incomplete transfer holds the input and
   output leases through recovery. No CPU mapping access is safe while
   either engine owns the shared plane. The [RGBP integration](../exynos-be/tests/compose.rs)
   exercises both data paths and stalls the virtual service independently.

The frame model accepts explicit line credits via `feed_with_lines`.
It reads the active width of each pitched DMA row and uses signed
8-bit luma residuals over nearest-neighbor expansion. Silicon filters,
residual coding, private tuning and overlap timing require separate
validation. Hardware references include
[is-hw-djag-v3.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-djag-v3.c) and
[is-subdev-mcs.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-subdev-mcs.c).

## Linux source references

- Register layout, scaling arithmetic and port capabilities follow
[is-sfr-mcsc-v11_0.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-mcsc-v11_0.h),
[is-sfr-mcsc-mmio-v11_0.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-mcsc-mmio-v11_0.h),
[is-hw-api-mcscaler-v11_0.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-mcscaler-v11_0.c),
[is-hw-api-mcscaler-v4.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-mcscaler-v4.h),
[is-hw-mcscaler-v4.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-mcscaler-v4.c),
[is-hw-mcscaler-v4.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/include/is-hw-mcscaler-v4.h),
[is-common-config.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/include/is-common-config.h),
[is-hw-chain.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-hw-chain.h),
[pablo-hw-chain-info.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/pablo-hw-chain-info.c).
- Channel layout, image packing and header arithmetic follow
[is-hw-common-dma.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/include/is-hw-common-dma.h),
[is-hw-common-dma.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-common-dma.c),
[format.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/v4l2/format.c),
[is-config.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-config.h).
- The second interrupt layout follows Google's
[mcsc.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/lwis/platform/zuma/mcsc.h). Queue and relative DMA behavior are in
[pablo-cmdq](../pablo-cmdq). Coefficient values come from the shared
[Exynos color tables](../../../spec/exynos-color) under GPL-2.0-only.
All 1260 luma and chroma entries matched the Samsung 11.0 source.
The driver and model use that license.

## Verification and scope

| [T1 properties](tests/geometry.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Stage composition and crop bounds | Scaling jobs and interrupt delivery | Scale limits and output extents |

`scripts/check.sh -p exynos-mcsc` covers 36 native tests and seven
Kani proofs. Twenty-six targeted Miri runs include the cross-engine
pipeline. The APB and C-loader removal sweep exercises 408 accesses.
The start, wait, recovery and stop debug futures measure 480, 280,
504 and 504 bytes. The WASI example `exynos_mcsc_wasm_demo` streams
two frames to all five output channels. An independent comparison
with Samsung's C helpers matched 778,659 geometries, including 208,605
with a second stage. The ratios, phases, filter indices and intermediate
dimensions matched across 43,604,904 bytes.

The model consumes live registers, reads each signed filter bank,
checks mappings, and simulates separable filtering, conversion, cropping
and mirroring. The integration test passes a displaced [GDC](../exynos-gdc)
stream through the scaler into an SMFC camera request and decodes the
JPEG back to pixels. The simulated bus records zero CPU frame copies.
A caller can supply a block encoder for opaque SBWC bytes. Without one,
a compressed command reports a model fault. The model uses clamped
edges, full-scale component arithmetic, first-sample chroma decimation
and a frame-ready handshake. Exact silicon rounding, dither, line timing,
FIFO depths and physical connectivity require hardware verification.
