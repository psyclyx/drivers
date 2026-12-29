# halos-cs35l41

## Scope and Linux sources

SPI-controlled Cirrus Logic CS35L41, with direct PCM, CSPL speaker
protection and monitor capture. The [codec and tables](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/amplifiers/cs35l41)
supply the chip registers, calibration maps, revision patches, ASP and
power sequencing. The [HALO loader](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/amplifiers/snd_soc_wm_adsp)
supplies the firmware formats and memory controller protocol.

## Layout and integration

- `wire` checks sample rates, PLL clocks, TDM slots and the converter.
  `Stream::endpoint` derives the shared `serial_audio` frame and slot
  masks from the same validated register settings. Before starting a
  shared bus, check every endpoint together with `serial_audio::Link`.
  Mode 3 releases SDOUT while disabled and in unused slots, as described
  by [the SDOUT binding](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/Documentation/devicetree/bindings/sound/cirrus,cs35l41.yaml).
  An omitted Hi-Z setting makes no guarantee about pin release.
  `otp` unpacks the two trim layouts. `power` handles errata and B2
  hibernation. `ctrl` owns the amplifier lifecycle. `spi_port` binds a
  borrowed SPI adapter, imposing a 4 MHz ceiling on OTP transfers.
- For mixed hardware and GPIO selects on Exynos USI, keep the native
  amplifier on the normal host. Bind the second amplifier to
  `host.secondary(cs)` through a dedicated `spi::external::Select`.
  See [the host driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/spi/spi-s3c64xx.c)
  for how the external route keeps the hardware select inactive.
  On a readable push-pull output, use
  `|active| line.write_checked(&mut pins, active)` to confirm each
  transition. Retain the select and bus on cancellation or failed
  release. Quiesce the master, then call `Select::release` before
  reusing either target. A completed transfer can still report a pin
  error. Check the chip state before replaying any operation.
- Instantiate one controller per chip with the measured inductor and
  capacitor, peak current, voltage limit and any shared boost arrangement.
  Supply pads, signal polarities, analogue settings and gate parameters.
  If reset or boost is shared, coordinate peers externally. Check that
  the adapter can clock OTP at the required speed.
- Use `reset_checked` for push-pull reset pins with immediate reliable
  readback, or `reset` if the pin cannot be sampled. Keep power stable
  and repeat the full pulse after cancellation or failure. For a shared
  reset, quiesce all peers before asserting the line. Call `after_reset`
  on each peer once the external pulse and both delays have completed.
  `start` accepts only an initial attachment, completed reset or clean
  shutdown. Confirm the chip has returned to its power-on state.
- Release reset, `start`, then `configure` the ASP. `dsp` uses the
  `cirrus-dsp` HALO family for optional WMFW and WMDR uploads.
  Supply trusted images, algorithm scratch space, gain limits, speaker
  calibration and coefficients validated for the connected transducer.
  Use named controls for DSP parameters. Load WMDR while stopped.
  Configure the first two DSP receive muxes with `dsp_inputs`. Use
  `peak_limit` to select mixer limits from 800 mA up to the approved
  boot ceiling, in 50 mA steps. B2 wake restores muxes, clock index
  and current limit.
- Start the audio clocks, check `wait_lock`, then `play`. `irq` runs in
  the control worker under an externally masked parent interrupt.
  Use `irq::trigger` for GPIO2's open-drain or push-pull source. For
  a shared line, poll every client, then resample upon rearming the parent.
  Check `Irq::unhandled` for unsupported active sources. The controller
  masks them and leaves the status latched for inspection.
  A protection shutdown leaves the output muted until explicit recovery.
  Boost gating and strobe deassertion are checked before proceeding.
  Cancellation in `Starting` during IRQ release requires external mute
  and reset. A failed release also blocks playback until reset.
  Stop before gating the source. Suspend B2 firmware with `hibernate`
  and `wake`, or `shutdown` for cold removal. On interrupted control or
  failed power transition, mute externally, reset and reapply settings.

## Live volume and firmware updates

`Level` maps the ALSA mixer scale to eighth-dB attenuation and a separate
analogue gain. For a receiver-to-speaker use change, `ramp::automatic`
tests the monotonic interval since the receiver stopped, including a
live switch at zero. Build a `ramp::Ramp` from the two attenuations and
independent segment durations. Use `plan.current()` as the initial
level and call `ramp` after playback starts. To service interrupts
between steps, iterate over the plan, wait each `Step::interval` and
call `ramp_step`. Each step verifies the preceding volume, gain, mute,
output and protection status before applying a change. Dropping the
plan between steps leaves the last confirmed level in effect.

Use `write_control` for ordinary data. It verifies each stable, readable
word. Use `acknowledge` only with a WMFW user event. For active CSPL updates,
`update::Parameters` checks a binary count-prefixed array or prepares
one from native signed words or the comma-separated Linux format.
`fast_switch` checks all three symbols first and verifies readable
staging words before sending the command. A CSPL ERROR state triggers
mute. After a timeout or cancellation check `update_progress`. Resume
`Control` or `Switch` with `finish_update`, which only polls. A
`Limit` result indicates an unconfirmed converter setting. Mute, retry
`peak_limit` with an approved target or shut down and initialize again.
A pending limit prevents unmute, a new stream and hibernation. An
`Uncertain` result requires output isolation and reinitialization before
normal playback. A successful bus write followed by zero status is the
firmware completion convention. The protocol cannot distinguish a
silently dropped command from immediate completion.

For images with HOSTEVENT controls, call `unload_dsp` after stopping the
stream and before a new image or shutdown. It preflights the descriptors,
signals each shutdown event and stops HALO. Keep the exact WMFW bytes
and directory for that boot. Plain `shutdown` can stop the chip without
these references for firmware without lifecycle events or fault recovery.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| OTP, boost, PLL, rates, volume, lanes, SPI and mailbox | T1/T3 | Six proptests, boundary checks and eleven Kani harnesses |
| Amplifier | T2 | Three revisions, five OTP IDs, dropped writes, power, clocks, CSPL boot and retune, mailbox timeout, hibernation, IRQ releases, ramp timing, control permissions, interrupted updates, dropped data and recovery after a cancelled converter limit |
| Transport | T2 | Exynos USI SPI walkthrough, both probe audits on host and decoded bus, removal across 462 register accesses |
| Shared SPI | T2 | Dual playback, pin checks on every byte, cancellation, release recovery, both probe audits and removal across 54 USI and GPIO accesses |
| IRQ release | T2 | Cancellation at 31 transfer boundaries, dropped writes, unrecognized sources, probe audits and removal at 66 register accesses |
| Shared level | T2 | [Haptic and amplifier IRQ exercise](../../input/cs40l26/tests/shared.rs) with Exynos GPIO |
| Hardware reset | T2 | Two peers, interrupted hold and release, both probe audits and removal across eight GPIO accesses |

56 tests. The WASI example exercises direct SPI playback. Debug x86-64
futures in bytes with an Exynos USI adapter are 1304 for `start`, 1136
for `configure`, 1176 for `boot_dsp`, 1112 for `play`, 1032 for `stop`,
1208 for `service_irq`, 1008 for `hibernate` and 1608 for `wake`. Runtime changes use 1032 for
`ramp`, 912 for `ramp_step`, 880 for `peak_limit`, 952 for `dsp_inputs`,
1120 for `write_control`, 1312 for `acknowledge`, 1288 for `fast_switch`, 1152 for `finish_update`
and 1576 for `unload_dsp`. Both reset futures use 216 bytes on Exynos
pinctrl. Criterion targets SPI framing,
clock selection and trim decoding. No measurements.

## Known gaps

A0, B0 and B2 silicon only. PCM and monitor samples travel on the ASP.
The host provides the audio endpoint and enforces load-safe tuning.
No firmware packaging, tuning socket, userspace mixer, debugfs or
automatic transducer calibration. The model exercises register traffic
and firmware handshakes without simulating DSP execution, speaker
dynamics, thermal response or electrical timing. No hardware tests.
