# halos-exynos-dp

Samsung Exynos LINK and SST1 DisplayPort source for the 9865 register
layout. Supports RBR through HBR3, one, two or four active lanes, Type-C
orientation policy, SST over a branch, spread spectrum, FEC, progressive
RGB at 6, 8 or 10 bpc, and 2–8 channel linear PCM. Requires no allocator.

## Sources and scope

| Area | Linux reference |
|---|---|
| Clock mux, PCS, AUX, transfer units and stream generators | `display/samsung/cal_9865/{dp_reg.c,regs-dp.h}` |
| Link and audio encodings | `display/samsung/cal_common/dp_cal.h` |
| DPCD, training, HPD, modes, information frames and compliance | `display/samsung/exynos_drm_dp.c` |
| Cyclic DMA geometry and sequencing | `display/samsung/dp_audio/dp_dma.c` |
| Protocol constants and helpers | `include/drm/display/drm_dp.h`, `drivers/gpu/drm/display/drm_dp_helper.c` |

The shared `halos-dp` crate supplies wire types and masks. `halos-dp-aux`
owns native transfer chunking. The source implements `dp_aux::Aux`,
including fixed-address windows. `halos-fb`
provides EDID and raster timings. LINK has one register map and owns no
DMA allocations. The upstream display engine and combo PHY run as
independent providers. `halos-exynos-dp-model` models register timing,
clock and power requests, a receiver with programmable lane quality,
DPCD, E-DDC, interrupt acknowledgement and stream sequencing. Its VSYNC
generator uses the programmed clock and raster and coalesces delayed
interrupts without accumulating frame rounding error. For external
PCM DMA, `LinkModel::connect_audio` enables a timed FIFO at a caller
supplied address and depth. Service `audio_requests` with complete
DMA bursts using `audio_write`. The model follows the programmed
sample clock and burst size, tracks consumed words and raises
AFIFO_OVER and AFIFO_UNDER on excess or late data.

## Integration

1. Negotiate Type-C assignment and orientation first. Construct `Config`
   with the local feature limits and the allocated pin. Leave AUX
   inversion clear for hardware that handles polarity upstream. Supply
   a bounded asynchronous resource provider. An accepted vote is
   effective on return. Refusal leaves the previous state intact.
   Power and lane requests are absolute. Cancellation can make either
   vote uncertain, visible through `vote_status`. Release must work
   before or after an interrupted callback's hardware effect.
2. `start` powers the link and configures a low-rate link for AUX.
   `Request::Reserve` obtains or releases the display assignment from
   the shared USB owner. With `halos-exynos-usbdrd` call `configure_dp`
   for `Configure`, `activate_dp` for `Activate`, and `drive` for `Drive`.
   LINK selects the oscillator before PLL changes, waits for lock and
   enables TX clocks before activation. Release the PHY with `leave_dp`
   on release when configured. Reconcile incomplete PHY operations
   before confirming release. Quiesce affected USB traffic while
   reallocating lanes. Handle failed PHY operations at the provider.
3. Call `probe`, then `read_edid` for the base block and extensions.
   `Edid::new` exposes the preferred mode. `Audio::supported` checks one
   CTA extension. An empty branch can wait for HPD. The source also
   implements `i2c::I2c` with seven-bit addressing. Do not replay a
   failed combined transfer without considering partial writes.
4. Use `train` for full training, or `train_at` to select one rate and
   lane count. Clock recovery permits ten attempts and five repeated
   requests. Equalization permits six attempts. Failure lowers the
   rate first, then halves the number of lanes. A normal fallback
   exhaustion leaves AUX usable. `Trained` is required for `video`.
5. Validate the mode with `Video::transport` and enforce any additional
   sink, scanout and secondary-packet bandwidth restrictions upstream.
   Provide product metadata only when appropriate. Start upstream
   scanout and then enable the stream. Test patterns and the tone
   generator can run independently of scanout memory.
6. For audio, keep one idle `dma::Channel` reserved. Map `regs::AUDIO_FIFO`
   into that channel's bus address space. Provide a synchronized ring
   with at least two periods and complete 32-bit FIFO words per frame.
   Call `start_audio`, handle the provider's period interrupt, obtain
   `completed`, refill and synchronize the period before wrap. The DMA
   engine and caller own payload lifetime and cache maintenance. A
   sampled cursor cannot detect missed laps. `audio_fifo` reports
   the raw LINK buffer level and request and acknowledgment signals.
   Use it for diagnostics. The two register reads can observe
   different points in the handshake.
7. Bind `irq_handle()` after LINK startup and after each video start.
   `take_irq()` drains posted W1C writes before parent acknowledgement.
   The owner calls `on_irq` on the resulting `Snapshot` and rejects
   stale events across LINK and video restarts. Synchronize the parent
   IRQ and drain events before changing the stream or its audio channel.
   Process Type-C HPD IRQ with `service`. Stop audio, encryption and
   video before reprobing or retraining. Deliver authentication events
   to the security owner. `automated_test` supports EDID checksum,
   exact link training and PHY patterns.
8. For protected CRC access bind `integrity::Protected::new` to a
   `smccc::Monitor` and the physical LINK base. The adapter limits
   `SMC_DRM_DPU_CRC_SEC` to the two control words and three read-only
   RGB results and checks the reply in W0. Use a separate authentication
   client over `dp_aux::Aux` when secure firmware owns the link cipher.
   Keep the direct cipher routines idle in that configuration.
9. Disable CRC and encryption, stop the tone or DMA with the same
   channel, then stop video. Call `sink_power(false)` for D3 when the
   receiver is still attached. D0 requires retraining. Drain interrupt
   snapshots before `stop`. After cancellation, finish pending audio
   shutdown and `stop`. Retry a failed release. `reset_pending` covers
   both startup and stuck AUX recovery. Keep the power vote and clock
   live until `stop` finishes the hold interval and releases SW_RESET.
   After a failed AUX reset release, retry `stop` with the same clock.
   If LINK disappears,
   halt or isolate DMA and drain interrupts before `release_removed`.

### Arithmetic choices

Transfer units use the full kHz clock ratio, including the average
spread adjustment and the 976/1000 FEC payload factor. The reference
truncates pixel clocks to MHz. Asynchronous MAUD uses the rounded
512 × sample clock ratio with N=32768, including the 176.4 kHz rate
and HBR at 96 kHz. Audio packets describe the selected stream. Stereo
48 kHz at 16 bits reproduces the fixed reference audio header.

## Verification

| Area | Tier | Evidence |
|---|---|---|
| Whole crate | T0 | no_std, unsafe forbidden, clippy, bare metal, wasm32 and docs |
| Encoding and arithmetic | T3 | 7 Kani harnesses for AUX, timers, PCM bursts, FIFO status, bandwidth, CRC addresses and training |
| Wire and payload | T1 | 5 properties plus audio clock vectors |
| AUX | T2 | 11 tests including full-width ones, retries, stuck hardware, combined I²C, EDID, cancellation at reset assertion and release, and isolation |
| Link | T2 | 10 tests for capabilities, all training patterns, fallback, topology, compliance and faults |
| Stream | T2 | 8 tests including video rollback, audio DMA failure and cancellation, IRQ and protected register access |
| Playback | T2 | `tests/pcm.rs` follows PL330 period interrupts through ring refill, FIFO playback and recovery after HPD loss of equalization. Also checks overflow, repeated late bursts, removal and partial-frame rejection |
| Integration | T2 | Real Exynos combo PHY and PL330, both DECON outputs with EDID-based raster from DPP DMA through the mixer, VSYNC and delayed acknowledgement over 20,000 frames |
| Interruption | T2 | 40 provider cancellation boundaries, failed release after power loss and stale IRQ rejection |
| SMCCC | T2 | 3 tests for exact frames, address restrictions, partial denials and removal |
| Boundaries | T2 | register and fence audit, exhaustive removal during bring-up, stream operation and shutdown |
| Placement | T1 | 1 Send check |

51 integration tests. The exhaustive removal sweep runs natively. The Wasmtime example
`exynos_dp_wasm_demo` trains a sink, displays its preferred timing,
starts a tone, processes VSYNC and stops. Debug future sizes in bytes
using `ZeroMmio`, `NopHal` and the DMA channel model are 712 for start,
1024 for probe, 1432 for train, 736 for read_edid, 648 for video, 992
for service, 1672 for automated_test, 448 for start_audio, 192 for
stop_audio and 696 for stop. Criterion benchmarks build. No timings
have been recorded.

## Known gaps

No MST payload allocation, DSC encoding, UHBR, interlace, YUV, adaptive
sync, HDR packet policy, compressed audio or automatic mode selection.
For firmware-managed authentication use `halos-exynos-hdcp` with
a dedicated trusted connection. Key handling and protected memory
remain with the security owner. The model checks training and
control ordering. Analog signal integrity, serializer jitter, FIFO
depth and DMA request thresholds need real hardware validation. No captured Linux trace or
physical device has been used.
