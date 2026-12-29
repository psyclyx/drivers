# halos-exynos-be

Samsung RGBP 1.1 Bayer processing, MCFP 10.1 temporal mixing and
YUVP 1.1 color processing. Use one controller per powered aperture.
[The shared command queue](../pablo-cmdq) provides direct APB
programming, DMA C-loader tables, FIFO synchronization, frame IDs,
interrupt snapshots, cancellation and reset. Each processor selects
its own startup policy and checked register map.

| Processor | Default IP version | Frame path |
| --- | --- | --- |
| RGBP | `0x01010000` | Live Bayer to live or memory YUV with optional luma detail |
| MCFP | `0x10010000` | Live or memory YUV with temporal references, motion, maps and weight updates |
| YUVP | `0x01010000` | Live or memory YUV with segmentation, CLAHE and dynamic range maps |

## Programming

1. The caller supplies power, clocks, routing, I/O address translation,
   cache attributes and any upstream or downstream frame agreements.
   Choose `Config::new(block)`, adjust the timeouts and supply disjoint
   pinned buffers. An optional C-loader allocation also takes the
   bus-visible register base. Images and command pointers use 32-bit
   byte addresses. Live-only processing permits zero image buffers.
2. Start the controller. The command queue verifies the exact expected
   version. The alternate `Layout::Lwis` selects the published interrupt
   map independently. Use it with a specific IP identity only after
   confirming that revision's data registers and pointer encoding.
   The event decoder can also be used on its own. The nine observed
   interrupt triplets and event positions are tested against
   [the LWIS broker](../google-lwis). Those fields alone cannot
   establish the pixel register layout or a physical connection.
3. Build a `Job` borrowing one typed frame. Use `Sensor` for per-axis
   sampling in thousandths, a crop and radial shift. Conversion
   preserves the different Q10 and Q8 operations of the three blocks
   and rejects unrepresentable origins and signed offsets. RGBP can
   additionally program a calibrated `Shading` grid. `Job::loader_bytes`
   returns exact command space for the selected parameters.
4. Submit synchronously. The driver checks geometry, packing, calibration
   windows and buffer leases before publication. It disables unused
   channels each frame and writes all selected planes. Queue one ID at
   a time. Use `wait`, `poll` or ordered `irq_handle` and `on_irq`
   delivery. Avoid multiple concurrent consumers of write-one-to-clear
   status. Only the matching completion retires the ticket.
5. A missing interrupt, timeout or cancelled future can leave mappings
   busy. Stop external producers and quiesce any shared pipeline
   before `recover` or `stop`. For a vanished device the platform must
   independently stop all bus masters before reclaiming storage.

## Pixels and auxiliary data

- Raster widths are even from 16 to 8192 pixels and heights are even
  from 16 to 16382 lines. Y and interleaved CbCr 4:2:2 have the same
  height and pitch. `Packing::layout` gives the two 16-byte-aligned
  planes for `blit::Storage`. Select 8-bit, packed 10 or 12-bit, or
  10 or 12 significant bits in either end of a 16-bit word. YUVP
  accepts up to 10 bits. Internal MCFP history uses packed samples.
- RGBP supports the four Bayer orders and Q20 downscaling through 4×.
  A proportional reduction through 2.5× also supports the high-frequency
  decomposition path. Match `Frame::detail_shape` with
  [MCSC](../exynos-mcsc) `Input::recompose`. Connect a one-line
  [VOTF](../pablo-votf) service, arm the consumer first and use its
  one-shot `detail_input` loan as the RGBP output. Keep the mapping
  valid for both engines and quiesce the producer before ending the loan.
  The service addresses, modules and external clocks belong to the caller.
- MCFP bypass forwards the current image. Prepare writes a reference.
  First reads it on both previous-image paths and initializes the next
  image and confidence map. Normal reads prior weights and either
  replaces both references or skips both updates while streaming live.
  Supply separate read and write buffers. Optional motion vectors use
  four bytes per tile. The two dynamic range planes and the saturation
  bitmap use their respective byte pitches. `Weights::plane` covers
  4-bit and 8-bit even-byte tail packing at half resolution.
- YUVP routes confidence to noise, color and sharpening independently.
  The dynamic range reader accepts one or two grid consumers. Histogram
  rows are 1024 bytes. The plane helpers state row bytes, pitches and
  complete lengths. The public driver programs the paths. Useful image
  enhancement requires corresponding per-module tuning.

## Calibration boundary

`Table` accepts consecutive runs inside 734 RGBP, 485 MCFP or 1,640
YUVP pixel-register words. It excludes common control, security,
interrupts, DMA apertures, register holes, debug and reserved words,
and the separate lookup ports. The provider remains responsible for
individual register values, their processing effects and matching
the selected revision. Configure required state each frame and reset
before reusing a processor with incompatible profiles.

`Lookup` writes the bank selector and initial address or trigger, then
uses repeated writes to one data port. RGBP accepts pairs of 15-bit
values for up to 825 shading nodes. Tone and face tables share a bank
selector and have distinct ports. The 1.1 source budgets 2,560 words
per table. Supply the actual calibrated count for the IP revision.
The later 1.20 PMIO descriptors use 2,528. A prefix update preserves
the remaining RAM. No calibration blobs or module tuning are included.

## Source correspondence

| Block | Registers | Hardware operations | Frame policy |
| --- | --- | --- | --- |
| RGBP | [is-sfr-rgbp-v1_1.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-rgbp-v1_1.h) | [is-hw-api-rgbp-v1_1.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-rgbp-v1_1.c) | [is-hw-rgbp.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-rgbp.c) |
| MCFP | [is-sfr-mcfp-v10_1.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-mcfp-v10_1.h) | [is-hw-api-mcfp-v10_1.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-mcfp-v10_1.c) | [is-hw-mcfp.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-mcfp.c) |
| YUVP | [is-sfr-yuvp-v1_1.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-yuvp-v1_1.h) | [is-hw-api-yuvp-v1_1.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-yuvp-v1_1.c) | [is-hw-yuvp-v1_1.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-yuvp-v1_1.c) |

- Packing and channel strides follow [is-hw-common-dma.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-common-dma.c).
  RAM sequencing is cross-checked against [is-sfr-rgbp-v1_20.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-rgbp-v1_20.h),
  [is-sfr-yuvp-v1_20.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-yuvp-v1_20.h) and [pablo-mmio.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/lib/pablo-mmio.c).
- High-frequency link semantics follow [is-votf.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-votf.c),
  [is-votf-id-table.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-votf-id-table.h) and
  [is-subdev-mcs.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-subdev-mcs.c). The composition test
  connects compatible interfaces synthetically. It does not identify
  a silicon revision or topology combining those IP versions.
- The independent event layout follows Google's
  [be_core.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/lwis/platform/zuma/be_core.h)
  and the matching interrupt triplets in `zuma-isp-event-info.dtsi`.

## Verification and limits

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Image pitch and sample grids | Processing jobs and fault recovery | Plane layout and blending |

`scripts/check.sh -p exynos-be` covers 36 native tests and 11 Kani
harnesses. The proofs cover dimension encoding, formats, memory
bounds, mixer history, weight and motion arithmetic, map shapes,
signed rounding, calibration apertures, bank encodings and interrupts.
The APB and loader audits exercise 1,210 removal points. Thirty-three
targeted Miri tests include the live interconnect, cancellation and all
14 simultaneous temporal DMA channels. Independent
comparisons with Samsung C arithmetic matched 8,178 weight widths and
2,400 binned and cropped sensor cases across all stages, including
sharpening and lens shading. The start, wait, recovery and stop debug
futures measure 480, 280, 504 and 504 bytes. The WASI example
`exynos_be_wasm_demo` streams a Bayer frame through the loader path.
The CPU benchmarks cover projection and 14-channel planning. No
benchmark measurements or physical hardware results are claimed.

The model decodes registers, command payloads and mapped bytes,
including both RAM banks. It approximates bilinear demosaic,
full-range color conversion, nearest-neighbor reduction, a signed
detail residual, integer motion displacement and a running temporal
average. It fetches YUVP side maps and forwards the image without
reproducing private enhancements. A live model chain tests all three
processors through MCSC. The one-line virtual service completes 32
credits while the memory path uses the same detail bytes with zero
CPU frame copies. A stalled service leaves the scaler's shared input
and output leased. Timing, filters, confidence encoding and actual
silicon rounding require hardware validation.

Further work includes compressed image paths, RGB replacement DMA,
stripe and multi-frame FRO modes, auxiliary output FIFOs, private
statistics and tuning algorithms, secure routing and overlap timing.
