# halos-exynos-dpp

Samsung CAL 9865 display preprocessor. A channel reads graphics, video
or a round-corner mask, or writes mixer output to memory. Select the
channel capabilities at attachment and supply separate register windows.
No board or panel selection lives here.

## Reference and scope

Based on LineageOS `android_kernel_google_gs-6.1_google-modules`,
`display/samsung/cal_9865/{regs-dpp.h,regs-hdr.h,dpp_reg.c,hdr_reg.c}`,
`exynos_drm_{format,dpp,writeback}.c`, `videodev2_exynos_media.h`
and `cal_common/exynos_dpp_coef.h`. The coefficient data carries
Samsung's GPL-2.0-only license. The `exynos-color` specification crate
provides the shared filter taps and HDR table types. DPP retains its
writeback color matrices and its own stage validation.

* Linear RGB, 10-bit, FP16, NV12/21, NV16/61, P010, split samples, AFBC
  and SBWC address/stride calculations with bounds and alignment checks.
* Reflection, rotation, occlusion, Q3.20 scale, polyphase filters, line
  store, input and output CSC, HDR v2.2 transfer curves and matrices.
* Handoff, reset, QoS, shadow programming, interrupt and polled
  completion, deadlock recovery, drain and DMA ordering.
* CAL 9865 protected layer IDs from `exynos-smc.h`. Share one
  `Protection` across all DPPs on the display. Initialize it with the
  inherited mask. Call `set` with triggers inhibited and the target
  DMA idle. Route shared writes to EL3 and defer histogram and CRC
  changes from the first enable until the last confirmed release.
  A failed transport or unexpected master readback interlocks submit.
  Hold buffers and repeat the transition after recovering the service.

The caller supplies an IOVA within 32 bits. Hold mappings through
retirement. Mask DECON triggers while programming a frame. Serialize
coefficient bank changes and do not assign incompatible ratios to a shared
bank. A continuous refresh can reuse the mapping after a frame-done IRQ.
Keep the last mapping until the window stops or is replaced. Display
timing, clock votes, protected memory policy, compressed payload creation
and calibration data belong to the caller or other drivers.

For a command-mode update call `Frame::partial` on every input
before changing the display window. It clips a one-to-one source
(including reflections), translates mixer and occlusion coordinates
and rechecks fetch restrictions. Omit hidden inputs, and fall back to
full refresh on incompatible scaling, rotation, chroma or size.

Packed AFBC storage uses [halos-afbc](../../../spec/afbc).
The body reservation for P010 is 512 bytes per block. The display
decodes payload offsets in the trusted producer's header. Keep the
entire allocation mapped, including any additional producer padding.
`exynos_g2d::Format::afbc_scanout` produces the image and block selector
for supported common formats.

SBWC storage is checked with [`halos-sbwc`](../../../spec/sbwc).
The ten-bit 32-byte-alignment flag changes payload size and the start
of the header. The fetch pitch still uses the 64-byte-aligned block
unit from `exynos_drm_dpp.c`.

## Verification

The model fetches linear packed RGB and writes native packed pixels via
simulated DMA. It exercises nearest-neighbor sampling, register latching,
IRQ, reset and stalls. Compression, hardware filter arithmetic, YUV and
HDR processing are checked at register level. No bit-exact reproduction
of compressed images or HDR colorimetry is claimed.

Property tests cover scale steps, filters, reflection, storage footprints
and address limits. Partial tests check fetched pixels, chroma and
occlusion. Kani covers the scaler range, coefficient bank and
index bounds, interrupt fields, protection IDs and clipping offsets. The audit injects removal throughout
bring-up, secure handoff, scanout and drain. T2 models rejection, shared
routing, and a lost reply. Firmware policy and cryptography remain
outside the model. A WASI example reads back a DMA pixel.

On x86-64 in the debug test build, Send futures occupy 464 bytes for
reset, 504 for configure, 256 for finish, 392 for stop and 544 for recover.
Criterion covers frame validation and filter selection. No timings taken.
