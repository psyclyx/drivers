# halos-q6voice

## Scope and Linux sources

A single ADSP Common Voice Driver session over a borrowed APR packet
endpoint. Session creation, feature checks, device changes and teardown
follow [q6voice.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6voice.c).
PCM tap timing follows
[msm-pcm-host-voice-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-host-voice-v2.c).
The [CVD wire formats](../../../spec/q6/src/voice.rs) follow
[q6voice.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/q6voice.h) and
[apr_audio-v2.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/apr_audio-v2.h).

The manager (MVM), stream (CVS) and processor (CVP) have separate
service IDs and dynamically assigned DSP ports. A session can be shared
with a modem through dual control or owned by the application with an
explicitly attached vocoder. Call signaling, codecs for network
payloads, hardware wiring, gain policy and calibration data belong to
the embedding.

## Transport and setup

1. Open the ADSP APR channel. If other clients use the same channel,
   create one [qcom-apr](../../platform/qcom-apr) endpoint per host
   voice port using `qcom_apr::voice(port)`. Use `AUDIO` separately for
   [q6audio](../q6audio). Route and drain all clients while commands
   run. An endpoint backlog can block unrelated traffic.
2. Read the AVCS CVP level from `q6audio::Firmware::cvp`. Set
   `Config::cvp_api` and the parameter layout. CVD version discovery
   is independent. With `Config::LINUX`, an explicit unsupported
   version query selects the legacy interface. Supply a known version
   before startup for a peer with no version command.
3. Supply the application port, names and control mode. Reserve one
   packet buffer for the largest message, including the 20-byte APR
   header. Processor creation needs 64 bytes, stereo converter setup
   120, calibration 360 and maximum in-band vocoder data 666.
   Allocate matching transport intents. Large custom parameter batches
   may require more space.
4. Use `Controller::control_only` for in-band voice without mapped
   tables. Otherwise supply `Controller::new` with a 128-byte aligned
   descriptor allocation containing at least 24 bytes and separate
   whole-page `Window` allocations. Keep bus addresses valid and
   pinned. The controller validates ranges and overlaps, emits the
   descriptor and performs DMA sync and fences. `Window::new` requests
   read and write access from CVD. With `Window::with_access`, tables
   can be read-only and activity reports write-only. Shared vocoder pages
   require both permissions. Host PCM checks every tap at activation,
   using DSP read for injection and DSP write for capture. `map_command`
   preserves the chosen grant. Mismatched manual maps are rejected
   before publishing the descriptor. Platform DMA permissions stay
   with the caller.
5. Lease the port and an event callback with `bind`, then call
   `start` and `open`. Program clocks, codec and the matching AFE
   ports through their owners. Configure modem call state separately,
   for example with [qcom-modem](../../wireless/qcom-modem). The
   [stack test](tests/stack.rs) runs these services together.
6. Map required windows with `map`. Full control can select `shared`
   for out-of-band delivery. Call `graph` with the actual endpoint
   formats. CVD 2.2 introduces explicit topology commit, 2.3 adds
   endpoint media data, and CVP API 2 selects channel maps and the
   stereo output converter. The driver uses the separate echo format
   for an external reference. The fixed mono-to-stereo gains are
   unity Q14.
7. Build calibration registrations from mapped `Role::Tables` areas.
   Install them with `calibrate` in firmware order. The device,
   graph, volume and stream slots distinguish incompatible table
   variants. Do not replace live data. Use `run` to activate the
   processor, apply settings and start MVM.

## Events and transfers

A split-phase caller uses `try_submit` and `step`. The callback sees
each event before the receive scratch can be reused. Poll frequently
enough to meet the peer's frame deadlines. Optional settings include
TTY, DTMF, microphone status, HD voice, stream and device mute,
volume, recording, in-call playback, module properties, sound focus
and mapped source activity. Supply the appropriate service command
to `execute` for changes during a call.

- For in-band frames consume the borrowed bytes in `Event::Encoded`.
  On a request, `decode` publishes the downlink frame. In shared mode
  the decoder starts on page zero and the encoder on page one.
  `read_encoded` checks the reported byte count before copying.
  `consume` returns the page and can discard a corrupt frame.
- Start `Command::Pcm` over a dedicated mapped `Role::Pcm` window.
  Supply one or two different taps. On each time tick provide aligned
  capture or injection ranges with `push`. Keep capture capacity at
  least the requested size, rounded up to a 128-byte boundary.
  Reserve the same 128-byte granularity for injected samples. The
  driver sends the exact count of signed 16-bit interleaved sample
  bytes. It clears tail padding and synchronizes the full DMA span
  read by the DSP. A zero-length injection has no DMA accesses.
  `read_pcm` consumes each returned recording, preserving it on a
  short output buffer. Finish the taps before changing devices.
- A one-way transfer returning false encountered backpressure and
  retains its request. Retry the same transfer. A second unsolicited
  ownership grant on a still-owned page, a mismatched PCM return
  address or an oversized PCM completion fails the channel.
- `Command::Source` targets a dedicated activity window. Read the
  acquired position and strengths with `source` after completion.

## Transitions and recovery

Use MVM standby and start for hold and resume. For an endpoint change
call `pause_device`, update the underlying hardware, run `graph`,
install the replacement CVP calibration and explicitly start MVM.
The original manager, stream, stream calibration and processor remain.

`stop` retires optional taps and controls, stops the call, detaches
and destroys service instances and unmaps all windows. The caller can
also evaluate `next_stop` after each acknowledgement. A rejected
command leaves prior state visible for repair or teardown. Split-phase
callers own their deadline. An async timeout or dropped future with
`pending()` set leaves the command live. Use `finish` before any
new control command. In particular, an outstanding map keeps both
the descriptor and its payload reserved.

On removal, a malformed reply, uncertain ownership or a DSP restart,
retain the controller and every allocation. Call `lost` on out-of-band
withdrawal, including the APR router and all affected service clients.
A different transport boot fails the client before any new transfer,
including when a new APR route has identical addresses. Before a
local `read_encoded`, `read_pcm` or source-tracking query, borrow
the controller with `client.checked(h)?`. Use `storage` directly
only when the caller supervises withdrawal and excludes concurrent
replacement.
Inspect `pending()` and the last acknowledged session for diagnosis.
Keep every window pinned until recovery. Quiesce the DSP, ensure
DMA has stopped and discard stale link data. Only then call
`after_reset`. If a controller was dropped with live mappings,
`Controller::reset_storage` can recover its descriptor and windows
under the same reset and drain conditions.
No I/O occurs on drop. Rebuild the session for the new firmware.
Drain old traffic before any token wrap.

## Verification and limits

| [T1 properties](tests/channel.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Call configuration limits | Voice sessions and DSP restart | Reply correlation and PCM ownership |

47 native tests include packet and shared-buffer paths, double-buffer
ownership, paired PCM taps, calibration, version negotiation,
cancellation, two simultaneous host ports and live AFE plus modem
clients. The direct removal sweep covers 66 transport accesses.
The GLINK, SMEM and IPCC sweep covers 111 MMIO boundaries with DMA
and fence audits. A further [restart test](tests/restart.rs) covers 261
accesses across an interrupted AVCS query, CVD command, active memory
mappings and reuse of handle numbers after full GLINK restart.
Miri covered the direct, GLINK and restart sweeps, the routed modem
and codec integration, independent host ports and the Send checks.
The [grant tests](tests/memory.rs) exercise narrower mappings across restart.
Tagged `qcom_dsp_dma` loans backed by SMMUv2 v500 exercise descriptor
reads, both vocoder pages, playback, cross-page capture and resuming a
cancelled unmap. A malformed paired PCM return preserves both loans
until reset. A 320-byte injection crossing a page checks the full
384-byte transfer, zero padding, exact wire size and neighboring blocks.
Randomized narrowband periods vary the slot and sample count.
Nine Kani harnesses cover permissions, padded range arithmetic,
readiness, reply identity, mapping rejection and buffer ownership,
including atomic validation of paired returns.
The [WASI example](model/examples/q6voice_wasm_demo.rs) exchanges
a synthetic packet in both directions.

Measured native future sizes with the test transport are 240 bytes
for `finish`, 472 for `execute`, 504 each for `start` and `map`,
512 for `stop`, 528 for `pause_device`, 544 each for `shared` and
`calibrate`, 560 for `open`, 720 for `run` and 808 for `graph`.

The model checks service ordering, packed records, mappings and host
memory access. It generates synthetic sample bytes. It does not run
a vocoder, enforce a physical frame clock or model analog acoustics.
Firmware-specific calibration contents, RTAC debug access and the
experimental neural source-tracking transaction are outside this
driver. Validation uses software models without physical hardware.
