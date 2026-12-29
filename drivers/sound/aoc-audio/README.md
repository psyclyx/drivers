# halos-aoc-audio

## Scope and Linux sources

AoC PCM, haptic PCM, compressed decode, microphone capture, call
sessions, mixer controls, detection and exposure monitoring. Command sizes and field layouts follow
[`aoc-interface-zuma.h`](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc-interface-zuma.h).
Sequencing follows the [AoC sound driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/aoc/alsa)
in `aoc_alsa_hw.c`, `aoc_alsa_pcm.c`, `aoc_alsa_compr.c`,
`aoc_alsa_card.c`, `aoc_alsa_incall.c`, `aoc_alsa_voice.c`, `aoc_alsa_voip.c` and `aoc_alsa_ctl.c`.

## Layout and integration

- Keep one `Link` per audio control service. Use `Service::name` to
  look up the firmware queue. Lend it and packet storage to `Link::bind`
  for a group of commands. The workspace must fit the largest possible
  reply or notification. The Linux command buffer is 1024 bytes.
- `command` lists 203 input and output IDs and their canonical layouts.
  For `MIC_LOOPBACK_STOP`, the generated header describes a header-only
  command. Linux's `aoc_mic_loopback` includes the rate byte on both
  edges. `Client::mic_loopback` uses this second layout. The header-only
  variant remains available through `simple`.
  `Client` checks
  service, counter, command ID and status. Use `Link::listen` to retain
  events arriving during any command on the lease. `Client::exchange`
  also accepts a per-request sink. Drain `Client::event` on service
  interrupts between commands. Keep one outstanding command.
  `pending` distinguishes unknown delivery from an accepted command.
  After a cancelled exchange or reply timeout, `wait_reply` can resume
  reception without sending the command again. Reconcile its effect on
  the interrupted operation. Starting another transmission retires any
  unresolved counter for this boot. At 256 retired counters, only reset
  or a matched reply to the latest request permits further sends.
  Untagged four-byte statuses cannot identify the current request with
  older replies outstanding. `Fault::Ambiguous` retains DMA ownership.
  Firmware must echo command counters.
- The control and data services must come from one firmware instance.
  Queue and ring adapters forward `generation` from the transport.
  A changed generation or missing generation report revokes a known
  link. For out-of-band loss, call `Link::lost`. After a confirmed
  watchdog recovery and a DMA fence, supply the new queue's generation
  to `Link::after_reset`. This also invalidates old detector, voice,
  capture and playback handles. Recreate all stream and progress
  trackers. For legacy endpoints, pass `None` and notify the link on
  every loss. Discard bindings when replacing a controller instance.
- `Playback` owns a source and its sink bindings. Reset the ring with
  `google_aoc::Port::reset_write_pointer` before preparing a reused
  source. This alone does not empty it. Wait for the firmware flush
  or configuration acknowledgement, verify `Data::reset`, then queue
  samples and start. Use a separate ring for `decoder_eof`. Pause,
  metadata, partial drain and frame count operations share the decoder.
- For mapped PCM or decoder offload, use `google_aoc::Controller::mapped`
  and hold the local producer or consumer exclusively. The published
  `mapped::AAUDIO_PLAYBACK` and `mapped::AAUDIO_CAPTURE` services use
  dedicated boot heaps. `mapped::OFFLOAD` uses its service ring. Match
  the device's granted extent against `Mapped::segment` before binding
  any pages. The standard offload mapping is eight MiB. For dynamically
  allocated pages, use [the control service](../../platform/google-aoc#control-service-and-ap-sleep)
  to grant the stopped ring. Wait for `Completion::Mapped` and borrow
  `client.ring` instead of the raw mapped lease. After closing the
  stream, complete `begin_unmap` before recycling its memory.
- After preparing a playback source call `Playback::mapped`. For a
  capture tap, flush its input and call `Capture::mapped` between
  processor preparation and tap start. A `Mapped` tracker is specific
  to that binding and firmware epoch. Call `observe`, transfer the
  window and call `complete`. On output, fill the entire interval
  before publication. Start with the full free space for PCM. Decoder
  priming is capped at the negotiated buffer, then each poll fills
  the entire free space. Mapped PCM offload sets the corresponding
  codec option. On capture discard the copy on a completion error.
  `Window::lost` counts bytes overwritten between observations.
  `Mapped::poll` combines observation and completion for external
  mappings that have already initialized all output bytes. Observe
  at intervals shorter than 2^32 bytes of remote progress and discard
  all trackers after stop or reset.
- For decoder and rendered positions, take two `Playback::counters`
  readings in one session and use `Counters::since`. The entrypoint
  reports 48 kHz sample units. The result scales the difference to
  the negotiated rate. Decoder and rendered readings are independent
  commands and can represent slightly different instants.
- `serial::Port` validates I²S and DSP A or B backends before route
  activation. Supply the physical rates, container widths and slot
  order selected in the firmware. Use `Backend::pcm` for a backend
  matching the AP format. The backend may also use packed 24-bit
  slots. The control profile supports up to eight channels per direction.
  Pass the resulting endpoint to `serial_audio::Link::check` along with
  the codec endpoints. `serial::Clock` resolves CPU output, codec input
  and PLL clocks from frame, bit or fixed frequencies. The host
  applies these requests through the appropriate clock and codec
  interfaces. Slot maps and bit clocks are pin contracts, independent
  of the service ring's byte layout.
- Keep one `Capture` for each AP or ultrasonic processor. Normal, raw and
  memory-mapped taps can coexist on the AP path. Each has a separate
  `Data` and ring. Flush after reconfiguration. The main AP tap has
  no independent stop command. `close` stops the shared source, injection
  and spatial module. `DisplayPort` implements startup buffering and
  silence on underrun for the display feed.
- Call `Data::progress` on service interrupts or a timer. It derives
  period crossings from the peer cursor and handles short transfers.
  On capture overrun quiesce, drain and reset the stream. Keep exclusive
  host ownership of the corresponding ring cursor throughout.
- `mixer::Gate` pairs start and stop commands for independent firmware
  paths, including USB capture and playback, direct ultrasound, speaker
  AEC, voice processing and Bluetooth. Bind the service selected by
  `Gate::command` and switch it with `Client::gate`. Keep one owner per
  path. A HiFi playback session owns its USB playback gate. For haptics,
  `Client::haptics` selects PCM, effects or off separately from the
  playback entrypoint and physical actuator.
- Use `set_source_gain` for CHRE PDM, CHRE AEC and HD microphone
  processing, and `chre_aec_timeout` for the echo reference timeout.
  Check firmware support and apply load-specific gain limits. The
  selectors are independent of PDM hardware gain. `mic_process` and
  `set_mic_process` inspect or select the AP processor.
- `voice::Session` shares one telephony control between two directions.
  `voice::TeleCapture` selects an output service speech tap.
  Input service recording uses the separate `voice::Record` values.
  Bind the call's sources, sinks, PDM order, echo reference and optional
  injection rings separately. `mixer` handles processing parameters,
  mic power, gains, sidetone EQ and DSP modes. `mic_power_state` returns
  the full power byte. `Sidetone::parse` validates the three signed
  mixer fields before exposing stage or microphone indices. Use
  `set_decoder_channel` and `decoder_channel` for one channel's signed
  gain. Queries check the full 32-bit channel mask. A single channel
  update preserves the other gain, including for a zero value.
  `set_decoder_gain` resets the shared ramp before a stereo mute.
  `external` packs USB PCM,
  USB feedback and Bluetooth encoder descriptors. `Client::usb` uses V2.
  `Client::usb_v1` omits the bus and format fields for firmware using
  the original descriptor. The host coordinates
  external codecs, USB endpoint ownership and routing policy. For an
  optional hearing-aid compatibility amplifier, use `gpio::Line` on the
  caller-supplied enable pin. The Linux `hac_amp_en_get` and
  `hac_amp_en_set` controls in `aoc_alsa_ctl.c` use an independent GPIO.
  On push-pull pads with reliable immediate readback, configure it
  inactive with `output_checked`, use `write_checked` when changing
  routes and read the logical level with `read`. Keep it disabled
  across power loss and an uncertain call state.
- `detector` manages the hotword, ambient music, music break and media
  command engines. Supply one `Detector` per engine. Use `resident`
  for an installed model, or `new`, `write` and `load` when the host
  manages model lifetime. The published WRITE_MODEL command carries a
  32-bit offset only. The caller supplies an authorized staging transport,
  retains its storage until unload, and owns microphone permissions.
  Use `start`, process `Event::Detection`, then `close`. A borrowed
  model remains installed. A pending or failed detector requires
  external reconciliation before reuse. Configure preprocessing,
  offload and the recording tap separately. For hotword timestamps in
  AoC ticks, take a same-epoch sample with `google_aoc::Controller::correlate`.
  `aoc_command::clock::Stamp::to_host` translates nearby readings into
  boottime nanoseconds given the actual AoC counter frequency.
- `event` also parses AP recording notifications and exposure triggers.
  `Client::levels` returns up to 120 readings borrowed from at least 502
  bytes of packet storage. Measurements and RS2 use `binary32` without
  floating-point instructions. The caller owns volume policy.
- `processing` queries modules and taps and moves parameters through
  `Window`, a caller-mapped 32-bit AoC DMA range. Use disjoint send and
  receive ranges for a combined request. Keep the buffer pinned until
  acknowledgement or a confirmed remote reset followed by `after_reset`.
- If a control operation is interrupted, retry `close` while the same
  firmware is running. After reset discard the handles and reacquire
  each service. The host owns watchdog policy and firmware recovery.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Commands, interleave, ring cursors and geometry | T1/T3 | Nine proptests, packed vectors, nineteen Kani harnesses |
| Firmware queues and rings | T2 | Control faults, saturation, rollover, cancellation, calls, offload, simultaneous capture, display, injection, overrun, recognition, exposure, both loopback stop lengths, service-specific path gates, USB configurations and mapped parameter transfers |
| Serial ports | T2 | Two CS35L41 targets on one SPI bus, a CS40L26 I²C target, PCM playback, TDM sample routing, monitor slots, idle pin contention and shutdown |
| Voice | T2 | Shared call legs, local amplifier enable on Exynos pinctrl, logical readback, both audits and removal across 21 combined mailbox and GPIO accesses |
| Transport | T2 | Real AoC service adapter, DMA and mailbox model, sync and fence audits, removal at all 56 access positions |
| Restart | T2 | Generation changes, abandoned command counters, same-address rings, interrupted mode query and stale control ownership. Removal across 42 accesses on two boots of one AoC controller |
| Mapped audio | T2 | Dedicated input and output heaps, decoder ring, two-part spans, loss, publication retry and counter wraps. Map and release acknowledgments with removal across 16 playback, 22 capture and 12 decoder accesses |

78 tests passed natively and under Miri with four property cases. The WASI demo renders two simulated PCM
periods. Debug x86-64 futures over the AoC port, in bytes, include
264 for `wait_reply`, 664 for prepare, 672 for start, 632 for offload
counters, 664 for pause, 720 for close and 632 for call acquisition.
Capture prepare, start and close use 760, 680 and 704 respectively.
The detector uses 616 for start and 672 for close. Exposure history
uses 416 bytes and parameter DMA uses 616. `gate`, `usb_v1` and
`set_source_gain` use 568, 600 and 552 bytes respectively.
`set_decoder_channel` uses 560 bytes. Criterion
targets encode descriptors and compute ring positions. No measurements.

## Known gaps

The service model simulates command state and ring traffic without
running DSP algorithms or a Bluetooth stack. Firmware images, model
training and staging formats, Android policy, ALSA integration and
operating-system page mappings remain outside the crate. Factory triggers,
legacy address-based WAV playback and one-shot decode are omitted.
The host supplies trusted firmware, codec-specific options, authorized
mappings and compatible service bindings.
The serial test uses a transparent PCM fixture and synthetic feedback. No hardware execution.
