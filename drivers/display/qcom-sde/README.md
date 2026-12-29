# halos-qcom-sde

Qualcomm Snapdragon Display Engine 6.6 with a DSI output. The caller
supplies the link mode, memory bank selector, register mappings and
display buffers. Clocks, power, bandwidth votes, IOMMU configuration,
DSI packet transport and panel programming remain with the embedder.

## Scope and Linux files

LineageOS `android_kernel_oneplus_sm4350`, `techpack/display/msm/sde`,
particularly `sde_plane.c`, `sde_formats.c`, `sde_hw_*.c`,
`sde_encoder_phys_{cmd,vid}.c`, `sde_encoder_dce.c` and `sde_crtc.c`.
The register layout and QoS levels follow `holi-sde-common.dtsi`.
Tiled layouts use the geometry in `display/media/mmm_color_fmt.h`.

* MDSS parent IRQ routing follows `sde_irq.c` and `sde_hw_interrupts.c`.
* VIG0 with bilinear QSEED3 Lite and CSC10, DMA0, RGB and YUV
  formats, UBWC 2.0, Smart DMA parallel and time-multiplexed pairs.
* CTL0, base and four blend stages, dim and exclusion rectangles,
  rounded-corner SRAM, output dithering and MISR signatures.
* DSPP0 inverse gamma 3.1, polynomial correction 4.0, HSIC, six-zone,
  skin, sky and foliage color adjustment and protection, picture dither,
  V histogram 1.7, value LUT and post-gamma 1.8. The direct write path
  follows `sde_hw_color_proc_v4.c` and `sde_hw_color_processing_v1_7.c`.
* One DSC 1.1 encoder with one or two RGB888 slices, PP0 and INTF1,
  TE and auto-refresh, seamless video refresh changes, VBIF service
  classes and halt control. Command mode needs a tear clock and source.
* Continuous splash follows `sde_kms_cont_splash_config` and the
  source-address readback in `sde_hw_sspp.c`.

## Integration

Register [the parent IRQ](src/mdss.rs) with a mask of powered, registered
children. Dispatch `pending` in iterator order and account for `unassigned`
before unmasking the parent. The parent status is read-only. The MDP
child uses the display engine's `irq_handle`. DSI and the rotator clear
their own status. Synchronize the parent before replacing the handle.

Bind either a quiescent device or a powered firmware display. Check
`handoff` and drain a live path via `stop` before reset. Retain the old
DMA mappings through drain. After `reset` and `configure`, install any
corner mask, coordinate the DSI host and panel, then submit a frame.
The mixer accepts one source per stage. A second occurrence of a pipe
selects its second rectangle. Use a dedicated mapping for each pitched
linear component, or one page-aligned mapping in plane zero for the
entire tiled allocation including any metadata. The `venus` surface
library computes the shared tiled strides, plane sizes and addresses.

For a running video path, `adopt` accepts a complete matching frame
and ordinary DMA leases from `Attached` or `Handoff`. First take
exclusive ownership, ensure firmware finished posting and displaying
the last frame and rule out unposted shadow updates. Keep clocks,
bandwidth, supplies and translations active. Readback checks the
timing, planes, mixer, compression, dither, VBIF and protection fields
without programming registers or acknowledging events. The DSPP must
be bypassed with no active histogram, signature capture or corner mask.
Check the DSI path separately. Deliver outstanding frame events, then
poll or use `arm_interrupts`. Keep the original leases until a replacement
frame completes or the source drains. On mismatch leave the mappings
in place and use `stop` before reset.

Firmware whose settings differ from this driver's can keep its picture.
`overlay::Overlay` adds DMA0 above it and touches only the control path,
that pipe, one mixer stage and the interrupt mask. It needs neither the
bus window nor the link configuration. Do not use it with a `Controller`
at the same time.

Synchronize buffers before submitting. Complete with `poll`, `finish`
or a separately captured interrupt. Deliver captured interrupts in
order before the next submission. A completed commit retires the
previous frame. A timeout or cancellation leaves storage owned by
the display until a successful completion or drain. A cancelled drain
retains the frame in `State::Stopping`. Keep power and clocks on and retry
`stop`. Interrupt handlers ignore stale completions outside active scanout.
Flush deferred snapshots before restarting. The controller verifies static
interrupt masks, histogram arming, TE routing and auto-refresh by readback.
Retain the source after a failed auto-refresh disable until a successful
disable or stop.

Use `submit_color` or `commit_color` to replace all DSPP0 color settings
at a frame boundary. The first frame defaults to bypass. Regular commits
keep the current profile. Transfer curves and polynomial coefficients are
borrowed only during submission. The coefficient triples are in RGB output
order. Use named polynomial terms when converting `msm_drm_pp.h` records
because the register layout exchanges GB and RB. Supply all calibrated
tables and packed curve parameters externally. The V histogram interrupt
locks one capture until `read_histogram` copies the 256 counts and rearms
it. A new profile or reset discards unread counts.

## Protected scanout

`security::restore_rotator_sid` programs the separate read and write
stream registers at each normal-world power enable, including firmware
handoff. It follows `sde_kms_init_rot_sid_hw` and `sde_hw_top.c`.
Use `submit_protected` or `commit_protected` with the complete buffer
table. The driver requires exactly one mapping to cover each component
and a single protection class across all components of a layer. Use
`hw::dma::memory::Protected` for device-only surfaces and `Allocation`
for a mix with ordinary overlays. Keep the pages, translation tables
and VM grants live until replacement completes or the display drains.

- `Domain::Pixel` uses protected video IOVAs in the attached secure
  context. Each Smart DMA rectangle has its own pair of secure bits.
- `Domain::Camera` uses contiguous physical preview buffers granted to
  CP_CAMERA_PREVIEW. Ordinary overlays retain their normal IOVAs.
- `Domain::Ui` uses a CP_SEC_DISPLAY physical grant and DMA0 on mixer
  stage three. Ordinary images are excluded. The controller inserts
  opaque dim-only transition frames, starts the mixer signature and
  halts the XIN clients in the SDE 6.6 catalog mask. Coordinate all
  other users of those clients before entry.

For physical surfaces construct `Controller::with_streams` with a
physical SCM descriptor, registered with QTEE if needed, and the platform
SID masks. Call `enter_direct` with a secure context-bank adapter and
SCM transport. Complete all submitted frames and call `leave_direct` or
`stop_direct` before releasing any backing pages or power. Bank changes
are journaled. Retry `leave_direct` after cancellation or a lost reply.
After hardware loss, independently isolate DMA and reset the display
and bus before calling `isolated`. Recover storage via `into_buffers`.
The caller supplies authorized grants for the selected VM and handles
cache maintenance and synchronization across engines.

This follows `sde_plane.c`, `sde_hw_sspp.c`, the secure transition and
blend checks in `sde_crtc.c`, `_sde_kms_secure_ctrl`, and
`sde_vbif_halt_xin_mask`. Debug signatures and histogram reads are
unavailable during protected scanout. Secure capture programming remains
active until the last UI frame is retired and CP_PIXEL is restored.

## Verification and gaps

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Delivery order and color grids | Scanout and shared interrupts | Coverage and histogram routing |

`Display::new` accepts the initial hardware revision and event stall.
The model samples linear 8888 pixels from simulated DMA and blends them
with constant colors. It models latches, a pending command transfer,
signature completion, mask SRAM and selected stalls. Scaling samples
use nearest coordinates. Compression, conversion, dither and signature
configuration are checked at register level. The model checks indirect
LUT writes and swaps and accepts injected histogram counts. It does not
apply the color transforms to sampled pixels, derive counts from those
samples, encode DSC, decode UBWC, model bus contention or compute a
hardware CRC.

[MDSS tests](tests/mdss.rs) drive the SDE, DSI and rotator models at the
same time, check the summary after each acknowledgment and cover parent
removal. Other tests exercise the DSI host in tandem, compare register images and verify
recovery. Forty-five tests cover the SDE. Removal testing spans 489
accesses including a locked histogram, 345 accesses during protected UI
handoff and 226 reads during ordinary video adoption. Ten security tests cover
selector masks, storage coverage, physical buffer grants, UI interlocks,
interrupted transitions, recovery and verification of the displayed pixels.
A local comparison with the Linux direct writers matched 4096 synthetic
profiles across the DSPP register image and auto-incrementing LUT writes.
Kani checks MDSS line selection and dispatch, alpha factors, IGC routing, hold fields, rectangle protection bits and stream policy.
The WASI example submits a fill, an input curve and a secure UI frame.
The debug x86-64 `commit_color` future over `ZeroMmio` and `NopHal` is
296 bytes. Direct entry, protected commit, return and stop use 472, 312,
424 and 512 bytes. Hardware timing, physical isolation, color fidelity
and panel calibration remain unverified.
