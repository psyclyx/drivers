# pure-usb-audio

A pure, verified, `no_std` reimplementation of the Linux USB Audio Class
host driver (`sound/usb`) for Audio Device Class 1.0 and 2.0, over
[`pure-usb`](../../../subsys/usb)'s `HostController`. No allocation, no `unsafe`,
no locks, no atomics; dependencies are `pure-hw` and `pure-usb` only.

It binds an audio function from a parsed configuration, finds every
usable streaming altsetting (format, channels, rates, endpoint, sync
endpoint), walks the UAC2 clock graph to the source that drives a
terminal, sets the sample rate as Linux does for each release, and turns
a stream into isochronous packets sized to keep the device fed at the
sample rate, adjusted by explicit or implicit feedback.

## Scope

| Area | Implemented |
|------|-------------|
| Wire (`wire/`) | UAC1/UAC2 AC header, input/output terminals, feature unit, mixer/selector unit headers, clock source/selector/multiplier (`ac`); AS general, format type I/II/III (both releases), the class-specific isochronous endpoint, UAC1 discrete/continuous rate tables, the UAC2 layout-3 range block, `RateSet` (`stream`); SET_CUR/GET_CUR/GET_RANGE encodings for UAC1 endpoint controls and UAC2 entity controls and a decoder for any audio class request (`request`); 10.14/16.16 feedback decode and the Q16.16 nominal-rate conversions (`feedback`); `snd_usb_find_csint_desc` as a filter (`wire::cs_interface`) over the USB core's `DescriptorHeaders` walk. |
| Function binding (`function.rs`) | `snd_usb_create_streams` (UAC1 `baInterfaceNr`, UAC2 interface association with the NuForce "next interface" fallback, MIDI and non-streaming interfaces skipped, low speed refused), `__snd_usb_parse_audio_interface` (PCM pass then non-PCM pass, the altsetting validity checks, Roland vendor-class protocol, Dallas DS4201 and Blue Microphones fix-ups), `snd_usb_get_audioformat_uac12` (AS general, terminal link → channels/channel config/clock, format type), `parse_uac_endpoint_attributes` (the three places a CS endpoint may hide), `snd_usb_parse_audio_format` (types I/II/III), `snd_usb_audioformat_set_sync_ep` (generic part, with the 9-byte endpoint's `bSynchAddress` checks), `endpoint_set_syncinterval`, `snd_usb_parse_datainterval` (`usb_endpoint_max_periodic_payload` is `usb::wire::ch9::max_periodic_payload`). |
| Formats (`format.rs`) | `parse_audio_format_i_type` (UAC1 tags incl. "processed as PCM", UAC2 bmFormats and RAW_DATA, SD-90 and DS4201 fixes), `parse_audio_format_ii`, type III, the per-device rate fix-ups of `parse_audio_format_rates_v1` (C-Media 96 kHz, Creative 8 kHz, Jabra 48 kHz), the Line6/Rodecaster fixed rate, the Extigy restriction, `find_format`'s best match (avoid async playback / adaptive capture, then the largest packet). |
| Clock (`clock.rs`) | `__uac_clock_find_source` as a resumable state machine: sources, selectors (GET_CUR, out-of-range values, single-pin selectors, SET_CUR with read-back, `SKIP_CLOCK_SELECTOR`, read-only selectors), the `autoclock` fall-over to another input, multipliers as pass-through, Linux's 256-bit `visited` cycle check, CLOCK_VALID with the "can't tell, assume valid" rule and the single-rate (Denon) fallback. Bounded depth (8 nested selectors), no recursion, no allocation. |
| Control path (`ctrl.rs`) | `Config` (`Timeouts::LINUX`, `Retries::LINUX`), quirk values resolved once at attach into `Params` (the `CTL_MSG_DELAY*` and `IFACE_DELAY` pauses) with run-time findings apart in `Detected`; `snd_usb_ctl_msg` (Linux's GET/SET timeouts through the core's `control_msg`, `CTL_MSG_DELAY*`), `endpoint_set_interface` (the `-EPROTO` retry with 5/10/20/40/80 ms back-off, `IFACE_DELAY`), `set_sample_rate_v1` (endpoint SET_CUR, GET_CUR read-back, `sample_rate_read_error` three strikes (`Retries::rate_read_errors`), `GET_SAMPLE_RATE`), `set_sample_rate_v2v3` (validated walk, unvalidated retry, `IGNORE_CLOCK_SOURCE`, skip when already at the rate unless `ALWAYS_SET_RATE`, `SWAP_RATES`, read-back, TEAC family switch, final CLOCK_VALID), `snd_usb_init_pitch` (v1 and v2), `parse_audio_format_rates_v2v3` (two-step GET_RANGE), the probe-time per-altsetting setup (its ignored failures reported as `Event::Ignored` through `hw::ignore`), `snd_usb_endpoint_prepare`'s ordering (UAC1 / `SET_IFACE_FIRST` set the altsetting before the rate, UAC2 after), stream close (`IFACE_SKIP_CLOSE`). |
| Sizing (`packet.rs`) | `snd_usb_endpoint_set_params` + `data_ep_set_params` sizing (`freqn`, `pps`, `packsize[]`, `freqmax` with 50 % headroom clamped to wMaxPacketSize, `curpacksize`, `maxframesize`, `fill_max`), `next_packet_size` (remainder accumulator), `synced_next_packet_size` (Q16.16 phase), the explicit-feedback half of `snd_usb_handle_sync_urb` (format detection by shifting, the -12.5 %/`freqmax` window, re-detection). |
| Data path (`stream.rs`) | `Playback` (ring of frames with a mirrored guard for wrap-around, per-packet plan + `submit_isoch`, commit/underrun, in-order retirement, period accounting, implicit-feedback sizes), `Capture` (slot ring of `curpacksize` packets, frame truncation and "exceeds length, dropping"), `SyncEndpoint` (four 4-byte feedback packets in a driver-owned DMA buffer, `sync_for_cpu` + `DmaRead` fence, decode). |
| Quirks (`quirks.rs`) | `quirk_flags_table[]` — all 215 rows in Linux order, generated from `sound/usb/quirks.c` (string-matched rows included) — and all 34 `QUIRK_FLAG_*` bits with Linux's numbers; `snd_usb_init_quirk_flags_table`'s first-match lookup. |

## Linux files covered

`sound/usb/card.c` (`snd_usb_create_streams`, `snd_usb_create_stream`),
`stream.c` (`__snd_usb_parse_audio_interface`, `snd_usb_get_audioformat_uac12`,
`parse_uac_endpoint_attributes`, terminal lookup), `format.c` (all of it
except DSD and the Focusrite/Presonus filters), `clock.c` (all of it except
UAC3 BADD and the MOTU retry quirk), `endpoint.c` (sizing, sync interval,
`snd_usb_handle_sync_urb`'s explicit and implicit paths, `endpoint_set_interface`,
`wait_clear_urbs`' bound), `pcm.c` (`find_format`, `snd_usb_init_pitch`,
`snd_usb_audioformat_set_sync_ep`, the packet parts of
`prepare_playback_urb`/`retire_capture_urb`), `helper.c`
(`snd_usb_find_desc`, `snd_usb_find_csint_desc`, `snd_usb_parse_datainterval`,
`snd_usb_ctl_msg`), `quirks.c` (`quirk_flags_table[]`, the ctl-msg delay),
`validate.c` (minimum lengths), `usbaudio.h` (`QUIRK_FLAG_*`),
`include/uapi/linux/usb/audio.h`, `include/linux/usb/audio-v2.h`.

## Layout and ownership

```
src/
  wire/{mod,ac,stream,request,feedback}.rs   pure codecs
  format.rs     struct audioformat + pure decisions (find_format, sync ep, intervals)
  function.rs   AudioFunction::parse (descriptor half of card.c/stream.c, over Configuration::raw)
  clock.rs      ClockGraph + Walk (clock.c as a state machine)
  packet.rs     PacketSizer (endpoint.c sizing + feedback)
  stream.rs     Playback / Capture / SyncEndpoint (data path)
  ctrl.rs       Config, Timeouts, Retries, Params, Detected, Bus, Controller (async control path)
  quirks.rs     quirk_flags_table[] + AudioQuirks
  error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault { Disconnected, Transfer, Usb, Protocol }; ErrorExt
  proofs.rs     Kani harnesses
tests/{uac1,uac2,properties,send}.rs, tests/common/mod.rs (world / world_with(ModelConfig, Config) / bring_up / fast),
  tests/common/null_host.rs (a do-nothing host, shared with the bench)
benches/datapath.rs
```

The caller owns everything. `Controller` holds the parsed `AudioFunction`
(`Copy`, a few KiB: 16 formats with up to 16 rate sub-ranges each, a
16-entity clock graph) and `Config`. Each control-path call borrows a
`Bus` (host, HAL, the core's `Config`, the `Device`, its `Configuration`,
the device's current altsettings `[u8; 32]`, a ≥ 64-byte scratch DMA
buffer). A running stream is a `Playback`/`Capture` value (sizer + in-flight
FIFO, no buffers) over caller memory addressed by bus address, plus a
`SyncEndpoint<D>` owning its 16-byte feedback buffer. The payload never
passes through the driver: for playback the caller keeps the ring's first
`guard` bytes mirrored after its end (`Packet::wrap` says when a packet
uses them); capture completions report the slot offset and byte count.

Lifecycle: attach `Controller::attach`/`new` → configure `bind` → start
`open` + `Playback::fill`/`Capture::fill`/`SyncEndpoint::fill` → stop
`close` + `reset` → recover: isochronous errors never halt and are counted;
control failures are `Error`s and `open` can be retried.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::ac`, `wire::stream`, `wire::request`, `wire::feedback`, descriptor walks | T0, T1, T3 | 7 unit tests; 11 proptests (`cs_interface` over the core's walk equal to a transcription of `snd_usb_find_csint_desc` on arbitrary bytes, totality of every parser on arbitrary bytes, fixed-size round trips, the range-block parser against a brute-force expansion of Linux's loop, request builders ↔ decoder, rate encodings, feedback decode vs the Q16.16 formulas); Kani: `q16_rates_no_overflow`, `feedback_decode_total`, `rate_range_total`, `rates_v1_total`, `rates_v2_total`, `ac_parsers_total`, `requests_roundtrip`, `descriptor_walks_total` (what `cs_interface` and `raw_endpoint` do with any header of the core's walk, over any 12 bytes) |
| `format` (type I formats, fix-ups, intervals, sync ep, `find_format`) | T0, T1, T3 | 5 unit tests; 1 proptest (`find_format` sound and complete); Kani: `type_i_formats_total`, `intervals_bounded`, `select_sync_total` |
| `clock` (walk) | T0, T1, T2, T3 | 4 unit tests (current pin + set, invalid source fall-over, `autoclock` off, read-only selector, cycles, missing ids, multiplier, Denon fallback); 1 proptest over arbitrary graphs of up to 8 entities with arbitrary device answers (terminates, asks only about graph entities, each source checked once, success is a valid source); Kani `clock_walk_first_step` (first step on any one-entity graph, any start and policy: no panic, asks only about graph entities, success only on a source); scenario: selector fall-over on the UAC2 model |
| `packet` (sizer + feedback) | T0, T1, T2, T3 | 3 unit tests; 3 proptests (unsynced sizes sum to `rate·n/pps` within one frame and to exactly `rate` per second; synced sizes track `freqn·n` within one frame and never exceed wMaxPacketSize under any accepted feedback; feedback in either format, correct or mistaken, converges to within 0.1 % or is refused only outside the window); Kani: `sizer_new_sound`, `sizer_step_bounded`, `feedback_window_kept` (no overflow over the whole accepted parameter space; packets ≤ wMaxPacketSize; accumulator invariant; feedback window) |
| `stream` (data path) | T0, T1, T2, T3 | 1 unit test + 1 proptest (FIFO vs `VecDeque`); Kani `fifo_in_order`; scenarios below; property `playback_delivers_committed_frames` (any ring size, depth, chunking: the device receives exactly the committed bytes in order) |
| `function` + `ctrl` + `error` | T0, T1, T2 | 20 scenario tests against `pure-usb-model::audio` (below), 1 unit test (error mappings), the compile-time `Send` check (`tests/send.rs`) + property `parse_total_on_corruption` (512 cases of corrupted UAC1/UAC2 descriptor sets: no panic, accepted functions self-consistent) |
| `quirks` | T0 | 1 unit test (table size, string rows, vendor rows, bit numbers) |
| Syncs, surprise removal (cohesion pass 4, P4-e) | T2 | `tests/audit.rs` (2): `probe::audit::sync` (and `fences`) over UAC1 bind, open, a played stretch and close, and UAC2 bind (clock walk, GET_RANGE) and open at two rates, on the model host (which fences and rings a doorbell per transfer handed over): clean, no finding. `tests/gone.rs` (2): `ModelHost::vanish_after(k)` for every host operation of enumeration, bind, open, a played stretch and close, UAC1 and UAC2: every run ends `Gone`, none panics or hangs (each step bounded by `Sim::run_within`) |

`Bus` takes the configuration's raw size `R` (default
`usb::config::RAW_DEFAULT`), so a large UAC2 device's whole
configuration fits. The model's descriptors are built by named
builders, one per Audio 1.0/2.0 table, laid out from the specification:
the standard descriptors are `pure-usb`'s `ch9` types and the
class-specific type and subtype codes are this crate's `wire` constants
(the parsers are not used), instead of byte literals.

Scenario tests (`tests/uac1.rs`, 9; `tests/uac2.rs`, 11), against the model
through `pure-usb`'s real enumeration:

* UAC1 (QEMU-style speaker): attach; Linux's probe-time request sequence
  (SET_INTERFACE 0 → 1 → SET_CUR rate → GET_CUR → SET_INTERFACE 0); open;
  **byte-exact pacing** (120 packets, one per 1 ms frame, 192 bytes each,
  concatenation equal to the application's source across five ring wraps,
  period count); underrun; **stall on SET_CUR**; a device that reads back
  zero (three strikes); close (cancel + altsetting 0); **disconnect**
  mid-stream (every in-flight packet completes `Disconnected`, the control
  path reports gone).
* UAC2 (high-speed I/O box): attach through the IAD (three formats, clock
  graph, explicit feedback endpoint with `syncinterval` 3); rates from the
  clock's two-step GET_RANGE; **rate/format negotiation** (S32 at 96 kHz →
  alt 1, S16 at 44.1 kHz → alt 2, rate written before SET_INTERFACE);
  **clock selector** fall-over from an invalid external clock and use of a
  valid read-only one; **stalls** (selector write, rate write, GET_RANGE
  dropping every format); **explicit feedback** with the device 0.5 % fast
  (`freqm` = 48.24 kHz exactly, 4824 ± 1 frames per 100 ms, one packet per
  microframe, every packet ≤ wMaxPacketSize); nominal feedback over 1 s at
  44.1 kHz (44100 frames ± one packet, byte-exact at the device);
  **capture** (contiguous byte counter across 790+ packets, periods);
  **implicit feedback** (playback sizes equal the captured sizes, 2 % fast
  device produces 6/7-frame packets); **disconnect**.

Kani: 16 harnesses in `src/proofs.rs` (15 before cohesion pass 4, plus `descriptor_walks_total`), run with
`scripts/kani.sh -p pure-usb-audio`: **16/16 verified**. Kani found a real overflow during development: `RateRange::count` added one to `u32::MAX` for a continuous `[0, u32::MAX]` sub-range; it now saturates. Bounds chosen for time: `rate_range_total` and `rates_v2_total` use concrete steps (0, 1, 8, 1024; a symbolic 32-bit divisor made CBMC run over five minutes), and the clock walk is proved for its first step on any one-entity graph (`clock_walk_first_step`) while the whole walk over arbitrary graphs is the proptest `walk_total_and_sound` (a symbolic multi-step walk ran over nine minutes in CBMC).

Miri: the library tests (38 at the last Miri run) (unit + proptests at `PROPTEST_CASES=4`) pass under
`MIRIFLAGS=-Zmiri-disable-isolation miri test -p pure-usb-audio --lib` (isolation
off only for proptest's persistence lookup); the scenario tests are not run
under Miri (the simulator makes them slow there).

QEMU: `usb_audio_playback` in `harness/scenarios/src/usb_classes.rs`
(feature `usb-classes`, written by the coordinator over `xhci::hcd::XhciHost`'s
isochronous support) PASSES on QEMU `usb-audio` (UAC1, full speed): one
format found (interface 1 alt 1, endpoint 0x01, 48 kHz), rate set, 60
packets / 2880 frames in 60 ms, 0 errors, close OK.

Totals: 66 tests (`cargo test -p pure-usb-audio -- --list`: 39 library, 27 integration; 62 before Phase 4 of cohesion pass 4, which added the 2 audit and 2 removal tests), 16 Kani harnesses.

Control-future sizes (`tests/send.rs`, `size_of_val` over `NopHal`,
`HostDma`, a do-nothing host, x86_64): `bind` 2200 bytes, `open` 2280,
`set_sample_rate` 1608, `set_interface` 544. All are `Send` when the
caller's host, HAL and buffer are (checked at compile time with
`hw::testing::assert_send`).

Interrupts: none of its own (no registers), so no `IrqHandle`; the
host's completions are the only events.

## Performance

`cargo bench -p pure-usb-audio` (release, fat LTO, x86_64, this machine;
criterion point estimates) against `NopHal` + `HostDma` and a host whose
`submit_isoch` only accepts.
Measured before cohesion pass 4 and not re-run since:

| Bench | ns |
|-------|----|
| `size_unsynced_44k1` (one `next_packet_size`) | 4.26 |
| `size_synced_48k` (one `synced_next_packet_size`) | 4.06 |
| `playback_submit_complete` (plan + fence + `submit_isoch` + commit, then retire) | 12.4 |
| `capture_submit_complete` (post a slot, then retire with fence and frame truncation) | 13.3 |
| `feedback_complete` (DMA read, decode, detection and window check, resubmit) | 4.97 |
| `parse_uac2` (control path: whole UAC2 descriptor parse into an `AudioFunction`; `probe_uac2` before pass 4) | 497 |

## Integrating

```text
let config = usb::enumerate::configure(..).await?;            // keeps the raw descriptors
let mut audio = Controller::attach(&config, &dev, Config::for_device(&dev), 0)?;
let mut bus = Bus { host: &mut host, hal, usb: &usb_cfg, dev: &dev, config: &config, alts: &mut alts, scratch: &mut ctl };
audio.bind(&mut bus).await?;
let o = audio.open(&mut bus, Request { direction: Direction::Playback, format: PcmFormats::S16_LE, rate: 48000, channels: 2 }).await?;
let mut play = Playback::new(&o, dev.handle, FrameRing { base, bytes, guard }, 16, period_frames)?;
let mut sync = o.format.sync.map(|s| SyncEndpoint::new(s, dev.handle, fb_buf)).transpose()?;
loop {
    // write frames; mirror the first `guard` bytes after the ring end
    play.commit(n);
    play.fill(host, hal)?;  if let Some(s) = &mut sync { s.fill(host, hal)?; }
    loop {
        let polled = host.poll(hal);
        while let Some(c) = host.take_completion(dev.handle, play.endpoint()) { play.complete(&c); }
        while let Some(c) = host.take_completion(dev.handle, fb_ep) { if let Some(f) = sync.complete(hal, &c) { play.feedback(f); } }
        if polled != Polled::Backpressure { break }   // a full inbox: drain every endpoint, poll again
    }
}
audio.close(&mut bus, &o).await?;
```

The configuration's raw bytes (`Configuration::raw`, 512 by default;
`attach` refuses an incomplete copy with `Invalid::RawIncomplete`, so a
device with a longer configuration needs `Configuration::<I, E, R>` with a
larger `R`) and a 64–256 byte control scratch are all the memory the
control path needs; a UAC2 range reply longer than
the control scratch is truncated to the sub-ranges that fit.

## Known gaps

* UAC3 (BADD and full) is refused (`Unsupported::Uac3`); its altsettings
  are skipped and counted.
* No mixer (`mixer.c`): feature/mixer/selector units parse but no control
  is exposed; no MIDI streaming.
* Device tables beyond `quirk_flags_table[]` are not applied:
  `quirks-table.h` fixed-interface devices, `implicit.c`'s implicit-feedback
  lists (the generic `USAGE_IMPLICIT_FB` detection is), DSD formats,
  big-endian devices, the Focusrite/Presonus rate filters, the
  Tenor/"snap" feedback quirks, `snd_usb_audioformat_attributes_quirk`,
  `VALIDATE_RATES`, `TX_LENGTH` (refused), the MOTU clock-validity retry.
* Deviations: the "too small maxpacksize" check compares bytes with bytes
  (Linux compares the frame count with the byte count); a UAC2 range reply
  shorter than announced ignores the missing sub-ranges and sub-ranges
  holding only the rate 0 (Linux reads zeros from its zeroed buffer);
  rates above 400 kHz are refused by the sizer; selectors keep their first
  8 pins, functions their first 16 formats and 8 streaming interfaces,
  formats their first 16 rate sub-ranges (overflow is counted).
* Playback underrun waits for frames rather than sending silence; type II
  (MPEG/AC-3) formats parse but are not streamed (no frame size).
* No suspend/resume, no ALSA-style hardware-parameter constraint rules
  (the caller asks for one format/rate/channel count).
* Stop cancels whole endpoints (`HostController::cancel`, as
  `snd_usb_endpoint_stop` kills every URB); per-packet unlink
  (`cancel_transfer`) is not needed. No bulk or interrupt endpoint is
  used, so the host's halt-on-error rule never applies (isochronous
  endpoints do not halt).
* No lifecycle `State` enum, so no `hw::staged!`: the `Controller` holds
  no lifecycle state (several streams may be open at once, each its own
  value); the stages are the method calls in the Lifecycle table.
* `Timeouts` has no `hw::Bound`: nothing here polls; every bound is a
  transfer timeout the host enforces or a fixed pause.
