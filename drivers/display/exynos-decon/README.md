# halos-exynos-decon

Samsung CAL 9865 display controller for DSI, dual DSI, DisplayPort and
writeback. Sources are assigned DPP channels or solid colors. A commit
validates the entire owned window set before programming, publishes it
behind a DMA write fence, waits for RUN on start and gates command-mode
updates with the selected trigger. The caller can drive submit and poll
separately or use the bounded async commit.

## Reference and coverage

LineageOS `android_kernel_google_gs-6.1_google-modules/display/samsung`,
`cal_9865/{regs-decon.h,decon_reg.c,regs-dqe.h,dqe_reg.c,dpp_reg.c}`,
`cal_common/{decon_cal.h,dqe_cal.h,exynos_panel.h}`, and
`exynos_drm_{decon,dqe}.c`.

* Mixer and route control cover 14 windows, channel remapping, plane and
  pixel alpha, constant color, FIFO and SRAM allocation, urgency, early
  wakeup, PLL sleep, handoff, frame IRQs, CRC and stop escalation.
* For uncompressed DisplayPort, pass the progressive sink mode to
  `Timing::displayport` and to LINK. Both engines use the same active
  raster and depth. LINK owns sync timing and link bandwidth checks.
* DSC takes the same RGB888 picture parameters as the DSI host. Supports
  one or two encoders, up to four slices, command-mode partial updates
  and resolution changes. A region change uses `Fifo::resize`, including
  the return to full resolution. The CAL partial-update path rounds each
  FIFO width to four units even on restoration. Keep initial setup on
  `Fifo::calculate`.
* DQE v4 supports color matrices, input and three output curve sets,
  dithering, round-corner control, adaptive tone control and history,
  histograms, and CPU or DMA loading of a 17-cubed gamut table. Program
  the quality blocks first and request their shadow groups in the frame.
  Call `Dqe::window` with the same display rectangle as `Frame::region`
  on each partial update and on restoration. The tone grid retains the
  mode dimensions. Provide histogram ROIs relative to the new window.
  `tests/scanout.rs` pairs `exynos_dpp::Frame::partial` with the mixer,
  DQE, DSIM and DCS windows and drives TE through a full, cropped and
  restored scanout. The panel keeps the full-picture PPS.
  For firmware-owned histograms, pass `quality::Secure` with the physical
  DQE base and instance to `Dqe::new`. Stage `secure_histogram` only when
  that block accepts changes. `secure_bins` uses the SMC32 bulk transfer
  when provided with a physically contiguous buffer below 4 GiB and
  supported by firmware. A refusal or insufficient buffer space selects
  per-register secure reads. Conduit errors are returned immediately.
  Hold the gamut payload mapped until the upload completes or the DMA
  engine is quiesced. A failed upload leaves the mapping outstanding.

The platform owns clocks, display bandwidth, secure register access,
routing reservations, and power sequencing. Reserve a shared encoder or
FIFO once across simultaneous outputs. Serialize shared sub-block and
clock changes. Consume frame IRQs before reusing the polling interface.
The controller verifies static interrupt masks and hardware TE gates
by readback. It ignores stale completions outside active scanout.
After an interrupted drain, the controller remains in `State::Stopping`.
Keep clocks, power and frame storage until `stop` succeeds. Flush
deferred snapshots before restarting.
Defer histogram and CRC changes while protected scanout is active.
`tests/routing.rs` shows how to share the DPP protection mask with
`exynos_pmu::protected::Window` across quality-engine writes. Check
the shared fault latch before releasing the trigger.
A shadow transfer alone does not retire the previous framebuffer.

## Verification

The model latches on software, TE or video triggers. Tests combine an
actual modeled DPP pixel fetch with an alpha-blended window, check both
encoder register images against the panel PPS, and check writeback
routing, partial updates, resolution changes, gamut DMA and stalls.
Color transforms and compression are verified at register level. The
model does not emulate analog links, secure-world policy, display bandwidth
contention or bit-exact compression.

Property tests cover window ownership, colors, grids, timers and widths.
Kani checks FIFO bank expansion, compressed widths, channel mapping and
ten-bit colors. The removal audit covers 83 register accesses through
reset, scanout and drain. The WASI example checks a pixel and performs
histogram DMA. T1 checks bit fields and ranges. The T2 monitor endpoint writes the same
simulated counters to memory and services protected register accesses,
including removal and denial. T3 proofs also cover the SMC32 address
range and DQE/channel selector.

Send future sizes in the x86-64 debug tests are 392 bytes for reset,
464 for commit, 432 for finish, 240 for frame wait, 456 for stop, 432
for recovery and 264 for gamut upload. Criterion covers window validation,
color expansion and FIFO routing. No timings taken.
