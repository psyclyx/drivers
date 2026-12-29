# halos-cs40l26

## Scope and Linux sources

CS40L26A A1/B0 and CS40L27A A1/B0/B1/B2 haptics on I²C. The
[Linux Cirrus driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/amplifiers/cs40l26)
provides the wire definitions and sequences in `cs40l26.h`,
`cs40l26.c`, `cs40l26-tables.c`, `cs40l26-i2c.c`, `cs40l26-codec.c`,
`cs40l26-sysfs.c` and `cl_dsp.[ch]`.
The Android [DspMemChunk encoder](https://android.googlesource.com/platform/hardware/google/pixel/+/refs/tags/android-15.0.0_r1/vibrator/cs40l26/DspMemChunk.cpp),
[field definitions](https://android.googlesource.com/platform/hardware/google/pixel/+/refs/tags/android-15.0.0_r1/vibrator/cs40l26/DspMemChunk.h)
and [vibrator client](https://android.googlesource.com/platform/hardware/google/pixel/+/refs/tags/android-15.0.0_r1/vibrator/cs40l26/Vibrator.cpp)
describe the piecewise linear envelope (PWLE) bit stream.

## Layout and integration

- `wire` and `regs` define limits, commands, IDs, calibration, PM and
  register addresses. `i2c_port` implements the `cirrus-dsp` transport.
  Supply an I²C client, buffer of at least eight bytes, measured load
  limits, reset, clocks and power. Gain initially mutes the output.
- Use `reset_checked` for push-pull reset pins with immediate reliable
  readback, or `reset` if the pin cannot be sampled. Keep power stable
  and repeat the full pulse after cancellation or failure. For a shared
  reset, quiesce all peers before asserting the line. Call `after_reset`
  on each peer once the external pulse and both delays have completed.
  `start` accepts only an initial attachment, completed reset or clean
  shutdown. Confirm the chip has returned to its power-on state.
- `ctrl` validates firmware and owns the PM lock. After reset use
  `start` then `boot` with trusted WMFW and WMDR data. ROM-only mode
  requires metadata for the resident firmware. Reserve up to 33
  algorithm entries and a short-lived workspace large enough for the
  larger of the two sequencer controls. Keep the WMFW bytes and directory
  available for symbol lookup. Named writes require a writable,
  nonvolatile byte control of the exact length. Readable words are
  verified after writing. Use typed operations for firmware state,
  event routing, gain and waveform tables. Reset after a partial
  control write.
- `power` and `wseq`
  handle explicit-mode errata, boost short testing, limits, gates,
  IRQs, DC watchdog, brownout
  prevention and active and power-on script edits.
- `effects` and `wave` support ROM/RAM playback, five buzz slots,
  open-table upload and deletion, composite construction, PWLE payloads,
  gain, GP1 triggers or monitoring, and calibration. Deletion shifts
  later open-table indices. Keep the host effect registry synchronized
  and unmap dependent GP1 bindings first. Quiesce the trigger source
  and drain GP1 events before changing mappings. A failed or cancelled
  remap after a possible write requires reset. A partial buzz update
  invalidates its slot. Retry a failed open-table upload only while
  still in `Ready`, before the push. Staged words are verified first.
- Check `gain_pending` after a failed or cancelled volume change.
  Retry `gain` before a new effect. Stop and shutdown remain available.
  Stopping a stream with an unconfirmed gain restores silence. The host selects trusted
  tuning, supplies load-specific values and validates waveform contents.
- `irq` validates ring pointers, consumes one event per call and pulses
  fault releases. It verifies the queue read pointer before updating
  playback or calibration state. A failed acknowledgement or a cancelled
  release in `Starting` requires reset. For the native active-low level
  use `irq::TRIGGER`. Drain `service_irq` until `more` clears and resample
  the parent interrupt. Effect and calibration completions have no
  transaction identifier. `play` and `calibrate` return `Invalid::Pending`
  when earlier notifications are queued. Use `pending_events` to detect
  known work and `wait` to drain it before retrying. A clear software
  flag still requires normal IRQ delivery. Drain all known notifications
  before suspend and shutdown, including any left without a new level
  after acknowledgement. Use a clock that includes sleep for the HALO
  thermal model's elapsed-time update.
  Use `wait` for bounded completion with a caller
  event sink. `Stream::endpoint` validates serial port geometry before
  setup. Playback enables ASP TX1 and TX2. If SDOUT connects to the
  shared return line, describe both firmware-selected transmit slots
  and the pin's idle behavior with `asp::Feedback`. Check the resulting
  endpoint against its peers with `serial_audio::Link`. Pass `None`
  only when the feedback output is physically isolated.
  `asp` starts and stops I²S or TDM PCM with DSP, bypass or
  audio-to-haptic routing. Quiesce external triggers before starting.
  A clock handoff drains old events before arming the new ASP request,
  following `cs40l26_asp_start` and `cs40l26_clk_en`. A queued trigger
  cannot complete a new handoff. The host owns the audio controller.
- `stream_parameter` and `set_stream_parameter` cover SVC enable,
  inversion, boost disable delay, I²S attenuation, A2H volume and sample
  delay. A2H level starts at one. Firmware metadata must describe stable
  readable and writable XM words. B2 playback reserves its SVC bits
  until `stop_stream` restores only the bits it set. Read back after
  interrupting a single-word transfer. `voltage_monitor` reports the
  decimated 24-bit voltage or an overflow error.
- Suspend while idle. Leave supplies active for hibernation. Resume
  reacquires the PM lock, with a bounded address NAK retry and elapsed
  time reporting. Shut down before removing power. Assert reset and
  reinitialize after a cancelled or failed power transition.

## Calibration and playback tuning

Use settings authorized for the attached actuator and supply. Boot defaults
come from `Config`. Live updates last until firmware reload. Reinitialize
after a cancelled or failed multiword write.

- For playback use `stored`, `set_trim`, `compensation` and
  `set_compensation` while idle. B2 omits the stored Q word.
  `set_frequency_offset` accepts a signed `Offset` in Q14 units within
  ±100 Hz. Restore zero after the shifted effect. `set_dbc` applies the
  selected `dbc::Tuning` fields before changing dynamic boost enable.
- With calibration firmware, inspect `resonance` or
  `resistance_duration` for nominal timing. Run `calibrate` followed
  by `wait` with a separate caller deadline. Run `update_dvl` after
  successful resonance calibration. Use `measured` once all three
  F0, Q and DC resistance measurements are valid. Transfer the six
  equalizer words with `peq` and `set_peq`. For event-based inductance
  use `Calibration::Inductance` and read `inductance` on completion.
  The maintenance haptics branch uses `maintenance_inductance` with
  `calibration::INDUCTANCE` for the Linux two-sample timing.
- For large-signal characterization set the calibration temperature,
  run `Calibration::Load`, wait and read `load_profile`. The profile
  includes 47 words with two gain pairs. Retain the result and its
  load identity outside the driver. On matching playback firmware
  `apply_profile` checks the 38 EP destinations for range and overlap
  before requesting reinitialization and writing the coefficients.

## Preparing waveforms

1. Use `read_rom` and `wave::Table::rom` to check the resident table.
   For a RAM table use `ram_table` with the matching WMDR file and
   unpacked X or Y space. Each directory borrows its storage. Retain
   those bytes while preparing effects.
2. Add the tables to `wave::Banks::default()` with `with`. Pass typed
   sections to `compose` or an unpacked Linux custom payload to `custom`.
   Supply scratch for every expanded section and delay. The resolver
   accepts one nested level, rounds child amplitudes up, checks loops
   and derives the length from each PCM or PWLE entry. Indefinite sources
   need a duration. Repeated or duration-capped composite references
   need explicit flattening by the caller.
3. For a synthetic envelope use `wave::pwle::Program::write`. The caller
   supplies 8 kHz startup samples and up to 127 points with quarter-ms
   durations, signed Q1.11 levels and quarter-Hz frequencies. Chirps,
   active braking and optional 24-bit back-EMF targets are per point.
   Check actuator and firmware limits separately. `Program::parse`
   checks the entire single-pass bit stream. The three leading words
   are the type and features, header size and body size. The following
   word is the calculated sample count.
4. Use `open_space` to check the remaining slots and free bytes,
   including the header. Pass the returned bytes to `upload`. The low-level entry check accepts
   alternate type-12 payloads supplied by a trusted host. `read_open`
   gives a borrowed snapshot and exposes SVC braking times when supplied
   by firmware. Refresh after each upload, deletion or reset.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Limits, power sequences, ASP geometry, waveforms, PM and event queue | T1/T3 | Ten proptests, boundary cases, eleven Kani harnesses |
| Runtime | T2 | Six identities, ROM and RAM, PM replay, dropped writes, stalled DSP, startup short, GP1 remap recovery, waveform readback, interrupted gain, calibration and profile mapping, I²C cancellation, stream clocks, protection releases and queue wrap |
| Adapter | T2 | Exynos USI I²C walkthrough, probe sync and fence audits on both register views, removal at all 708 accesses including upload, deletion, calibration words, boost tuning and streaming |
| IRQ handling | T2 | Cancellation at 18 transfers, missed strobe and read pointer writes, probe audits and removal at all 52 register accesses |
| Shared level | T2 | SPI amplifier, I²C haptics and Exynos pinctrl, retrigger while masked, probe audits and removal at all 82 GPIO accesses |
| Hardware reset | T2 | Playback invalidation, cancellation in both delays, lost edges, removal and external recovery |

78 native tests. Miri covered the 708-access removal sweep in five
disjoint runs, the I²C host integration and four IRQ recovery cases.
The WASI demo downloads a synthetic image, plays a buzz effect and
cycles power management. Debug x86-64 futures in bytes on the
Exynos USI adapter are 1248 for `start`, 3168 for `boot`, 1544 for
`upload`, 1376 for `read_open`, 1712 for
`play`, 952 for `stop`, 2440 for `service_irq`, 2728 for `start_stream`,
720 for `suspend` and 2184 for `resume`. Runtime controls use 1096
for `write_control`, 1000 for `gain`, 1728 for `map_gpio`, 928 for
`set_stream_parameter`, 1352 for `set_dbc`, 1152 for
`maintenance_inductance`, 1856 for `load_profile` and 2472 for
`apply_profile`. Both reset futures use 208 bytes with the test latch.
Criterion targets trigger
packing, event queue decoding and sequencer operations. No measurements.

## Known gaps

No firmware packaging, persistent calibration store, automatic tuning
selection, ALSA or input-core bindings, logger export or SPI binding.
PWLE construction covers single-pass envelopes. The host owns tuning
overlays and multi-pass envelope profiles. The model exercises control traffic and
firmware handshakes without executing real DSP code or modeling a
physical transducer. No hardware tests.
