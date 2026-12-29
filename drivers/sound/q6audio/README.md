# halos-q6audio

## Scope and Linux sources

QDSP6 AVS client for core discovery, audio front ends (AFE), device
postprocessors and routing (ADM), playback and capture (ASM) and LPASS
hardware and clock votes. The protocol objects live in
[`q6`](../../../spec/q6) and [`apr`](../../../spec/apr). The sequencing
references are [q6core, q6afe, q6adm and q6asm](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp),
[msm-dai-q6-v2, msm-pcm-q6-v2 and msm-pcm-routing-v2](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc)
and the LPASS reference clock provider in [audio-ext-clk-up.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/audio-ext-clk-up.c).

## Service and memory ownership

- Open the APR audio channel on a running ADSP. GLINK callers supply
  channel intents and scratch space large enough for the largest
  packet in either direction. A full firmware service list needs
  340 bytes. Responses share the channel with asynchronous events.
- To share the channel with voice or keyword recognition, bind this client
  to the `AUDIO` route on a [qcom-apr](../../platform/qcom-apr) endpoint.
  The transport owns all other service routes and queues.
- Allocate one `Controller` per audio endpoint. Its event ring reserves one
  empty slot. Leave room for all outstanding periods and events that
  can arrive during the longest command. Use `bind` to lease the
  transport. Keep each resource on its original controller throughout
  its lifetime. The controller's generation tracks resets of that peer.
- `Client::start` probes AVCS readiness and service API versions.
  `Firmware::cvp` reports the voice processor API (independent of the
  CVD release). `Firmware::lsm` reports the listen manager API. Missing
  entries yield zero. Select the module layout for that firmware and calibration format.
  The transport can support legacy parameters and instance IDs. The
  `Config::LINUX` default is legacy with version discovery fallback.
- One command at a time. `command` waits within configured bounds.
  `try_submit` and `try_finish` expose the same operation for an
  external scheduler with its own deadline. Preserve the ticket over
  backpressure and partial progress. Pop queued events before
  continuing a split-phase operation if the event ring fills.
- `Client::receive` polls one notice. During a control operation,
  dispatch from `pop` instead. Match notices to their original streams.
  Drain transport and saved notices before reusing token values after
  wraparound. The channel ignores stale or unrecognized packets.
- `Mapping` owns a contiguous, page-aligned, whole-page allocation
  whose bus address is already valid in the DSP address space. Reuse
  it for external parameters and topology batches. Hold allocations
  pinned until successful unmap or reset. Wait for a request to
  complete before uploading a replacement batch. The caller owns
  cache attributes, address translation and payload validity. With
  [qcom-dsp-dma](../../platform/qcom-dsp-dma) supply `Port::tagged`
  and retain the SMMU mapping until AVS releases the handle.

## LPASS reference clocks

`Clocks` implements the AFE requests behind `qcom,audio-ref-clk`.
For core, NPL and standalone master clocks use `Source::Rate` with the
clock ID and frequency supplied by the platform. `afe::Clock::internal`
selects the uncoupled default root. A clock produced by an external
master can use `Source::External` with the chosen divider and internal
fallback. The host supplies any upstream PLL, pad selection and
optional output-enable register. Use `Source::Hardware(Block::Digital)`
for the audio hardware vote and `Source::Hardware(Block::Macro)` for
the macro hardware vote. Each distinct vote retains the nonzero DSP
handle until its last release.

Assign each [LPI pin controller](../../platform/lpass-lpi) and
[Bolero codec](../bolero) its own slot in the same LPASS manager.
Request the hardware vote before applying pin states. Restore or
quiesce those pins before dropping the pin controller's request.
Stopping the codec preserves the vote of any other live client.

## Bring-up and playback

1. Configure `Clocks` with the physical source for each logical clock.
   Bind the provider to an [LPASS manager](../../../subsys/lpass-clock).
   Share the manager with the digital codec. Select the actual
   frequency, root and divider for each path. Identical source aliases
   share one request. External clocks fall back to an internal source
   only on an explicit unsupported response.
2. Configure physical codec and bus resources. Supply the AFE interface,
   calibration and any extra options. A USB configuration sends the
   token, endianness and interval before programming the port. Start
   the `FrontEnd` and open a matching `Processor`.
3. Open a `Stream` in the corresponding direction. `pcm` maps the
   allocation, opens the session and sends its format. Configure
   compressed codecs with `open`, `compressed` or `configure` as
   appropriate for the selected codec. For the classic aptX decoder,
   open `asm::codec::APTX` and call `Stream::aptx` with a sample rate
   and the caller's `bt_hci::BdAddr`. The paired operation follows
   [msm_compr_send_media_format_block](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-compress-q6-v2.c).
   It keeps the stream in `Open` until the rate and address both have
   acknowledgements. A rejected address permits close or another
   configuration. After cancellation, resolve transport ownership
   before recovery. Pairing and authorization stay with the caller.
   For raw AAC, `configure` can take `asm::Format::AacPce` with the
   actual bit count of the borrowed element. Route the session to the
   postprocessors with `Client::route`. The host selects topology,
   volume, delay, reference ports, gapless policy and session IDs.
4. A period stream holds one to 64 outstanding slots. Choose a stride
   covering both the period capacity and a whole number of cache lines.
   `try_write` and `try_read` return a tag or backpressure. Start via
   `control().run`. For each notice call `complete`. A successful
   captured period remains reserved through metadata inspection, frame
   reads and sample copies until `release`.
5. For push or pull mode use `SharedStream` with separate position and
   data allocations. Prefill playback before running. Poll `position`
   more often than once per revolution, including the first publication
   after run or resume. Align the hardware pointer with `period_pointer`.
   Transfer whole frames within the last observed bounds. A late poll can
   hide complete revolutions. The reported loss counts only the observed
   advance. Size watermarks and schedule refills to stay clear of concurrent
   DSP access.
6. Drain or pause and flush, remove matrix routes with an empty
   processor list, close streams, close devices, stop AFE ports,
   release clocks and call `Controller::stop`. A rejected stream open
   can leave a valid mapping. Retry the open or close the mapping.
   A rejected unmap can be retried without closing the session again.

When the DSP wall clock can hide a complete revolution, or a running
or paused stream publishes a malformed stable position, `needs_realign`
blocks transfers and resume. Later observations cannot recover missed data.
To discard that data, follow [the shared PCM stop sequence](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-q6-noirq.c#L419).
`SharedStream::flush` pauses a running stream and issues FLUSH. Only after
both responses does it scrub the active ring and rebase the host cursor
at the published hardware offset. If it returns `Ok(None)`, retry
`try_realign` on the stopped session. Close and reopen if the DSP cannot
publish while stopped. The first new observation after rebasing may span
an arbitrary pause, so the caller must enforce the first poll deadline.
After an interrupted or unanswered command follow the reset path below.

## Matrix timing and device loopback

Use `Session::sync` for playback rendering windows, local STC rendering,
rate matching and smooth clock adjustment. Configure smoothing before run.
The mixer compares session time minus buffer timestamp in microseconds,
with millisecond granularity. An ASM delayed run accepts up to 150 ms.
`Session::clock` reads the v3 matrix clock in either direction.
`timestamp_flag` preserves bit 31 verbatim. The header and downstream
callback disagree on its interpretation. `Session::timing` also supports
the older clock, path delay and signed adjustments.

For a direct AFE loop, start both endpoints and call
`FrontEnd::loopback` on the source. For calibrated sidetone use
`FrontEnd::sidetone`. Supply optional biquad calibration and the per-path
gain in Q13. Disable the path before closing either endpoint. The virtual
`AFE_LOOPBACK_TX` name is resolved to a host-selected reference port in
[msm-pcm-routing-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-routing-v2.c). Pass that physical port.

`Loopback::pcm` implements the two matrix routes of
[msm-pcm-loopback-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-loopback-v2.c). Open the link and route live capture and playback
processors with `route` on each side. Start with `run`. The low latency
variant uses PCM on the transcode command. The regular variant uses
loopback v2. For [msm-transcode-loopback-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-transcode-loopback-q6-v2.c) use
`Loopback::new` with an `asm::Link` and optional window. Assign a
compressed processor on any compressed side. The common downstream
decoder supports PCM v3, AC-3 and E-AC-3 to PCM v3. DTS depends on
firmware support. TrueHD appears in the frontend list but the Q6ASM
transcode open rejects it. Keep both processors until `close` removes
their routes. A rejected open or close preserves acknowledged steps.
Select a different free session on a busy open. Never reuse an ID
following uncertain delivery without a reset.

## DMA through a decoder or encoder

`Transcoder` follows the non-tunneled sessions in
[audio_hwacc_effects.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/codecs/audio_hwacc_effects.c) and [audio_aac.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/codecs/audio_aac.c).
Supply an `asm::Link` with `Bridge::Memory` and separate non-overlapping,
page-aligned input and output banks. The downstream PCM format is v2.
`pcm` opens an effects session and applies the output configuration
before the input. For encoded formats, call `open` and configure any
required media or encoder blocks before running. `Direction::Playback`
selects input and `Direction::Capture` selects output.

Post writes and reads independently. Allow space for frame descriptors
at the front of a metadata-enabled output period. Pass each notice to
`complete`. Inspect and copy captured output before `release`. Pause and
flush to discard both banks. `close` closes the session once and unmaps
the two allocations in reverse order. Retry after explicit rejection.
The model exposes decoder input as `output` and sources encoded data
from `input`, so fixtures can supply arbitrary DSP results.

## Gapless tracks

`Gapless` implements the two-stream playback sequence in
[msm-compress-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-compress-q6-v2.c).
Use one free ASM session with stream numbers 1 and 2, one playback
route and one DMA ring. Call `open` for the first
`q6::asm::gapless::Track`, start with `run` and use `try_write`.
Each track has its own decoder format and initial and trailing trim.
`next` stages a compatible track without changing the active PCM frame
size. The decoder family, processing depth, mode and topology stay
fixed. A rejected step can resume with the same parameters. Use
`cancel_next` before an EOS to discard staged work.

After reclaiming the last buffer, call `try_advance` until the outgoing
EOS and zero-byte marker are published. Dispatch notices to `complete`.
At `Transition::Ready`, call `promote` with the desired hold or `None`
for the downstream decoder delay. It starts the next decoder after the
remaining hold from marker handback. Playback can proceed while the
old track finishes rendering. After its matching rendered event and
successful promotion, call `retire` to close the old stream. The same
pair can alternate indefinitely. Use `drain` for the final track and
`close` to release the mapping. The caller supplies the progress loop,
queue capacity, drain deadline and abort policy. Close both streams
after an explicit EOS or marker failure. Recover after a confirmed
remote reset if delivery becomes uncertain.

For local DMA operations that take a controller, pass
`client.checked(h)?` to check the transport boot before accessing
shared data or taking a completion. Use `Mapping::upload_checked`
for a mapped payload. Direct controller and buffer access requires
the caller to exclude concurrent withdrawal and notify the driver
of service loss. The LPASS provider also checks its boot and physical
clock mask before accepting a cached vote.

## Failure and recovery

Errors from a published command can leave unknown remote ownership.
Timeout, malformed resource reply, transport loss, cancellation or an
undrainable event queue can mark the controller failed. For out-of-band
withdrawal call `lost` on the APR router and each client. A changed
transport boot also invalidates a client when it reuses an APR port, even
if the same route and token have been assigned again. An unfinished
control transaction can be inspected through `interrupted`. Its request
may have reached the DSP. Never retry that ticket. Retain every DMA
allocation. Quiesce and reset the DSP, discard stale link data,
call `Controller::after_reset`, then recover each mapping or stream,
clear the device owners and clock provider, and reset the clock
manager. Reacquire the service before starting new work. Dropping a
resource performs no I/O. Callers issuing raw AVS commands own those
resources and must clean them up independently of the typed leases.

## AFE proxy and DTMF

Use `afe::ProxyDai::linux` with a host playback or capture port, PCM
rate, channel count and exact bytes per period. Supply a page-aligned
allocation and a caller-owned slice of 4 through 384 `proxy::Period`
slots to `proxy::Stream::new`. Slots default to a 64-byte aligned
stride. Use `with_stride` for a larger cache line. Adjust the jitter
allowance, watermarks and interleaving before creating the stream.

1. Open the port and dispatch its Start notice through `complete`.
   The peer can send the notice before the start response. Reserve
   at least three entries in the event queue for this sequence.
2. Drive `try_write` or `try_read` once per `interval` from a host timer,
   following [msm-pcm-afe-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-afe-v2.c).
   The timer supplies cadence. The host owns any resampling and handling
   of low or high watermarks. A Stop notice inhibits further offers.
3. Pass each notice to the relevant stream. A successful read holds
   its tag through `copy` and `release`. Backpressure leaves the producer
   at its current slot. A delayed completion cannot free a different one.
   After controller loss, queued returns remain diagnostic only. They
   cannot transfer capture ownership or issue DMA syncs.
4. Drain all periods before `close`. Dispatch queued notices before
   reusing that port. A rejected setup or teardown keeps acknowledged
   resources for retry. Retain the allocation until close succeeds or
   recover the stream following a confirmed remote reset.

`FrontEnd::tone` controls the generator on a running playback port.
Use `q6::Tone::for_symbol` and `afe::Pulse` as in
[msm-pcm-dtmf-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-dtmf-v2.c). The command
returns when the DSP accepts the pulse. A duration of `u16::MAX`
requests continuous playback. Send `None` to stop it.

## Digital ports and module events

- Set up the selected transmitter and confirm sink formats before
  `FrontEnd::display`. The AFE and transmitter must use the same channel
  allocation. Follow [msm-dai-q6-hdmi-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-dai-q6-hdmi-v2.c)
  for the shared DP/HDMI endpoint. An explicit legacy fallback accepts
  only ADSP_EUNSUPPORTED for the stream and controller indices and
  returns `false`. Call `start` after configuration. Keep the cable and
  transmitter active until `stop`.
- For S/PDIF call `Spdif::start` with a source mux for capture or
  channel status for playback. Retain the hardware path and clocks
  through `Spdif::stop`. Follow [q6::afe::spdif](../../../spec/q6)
  for the two status formats. `update` changes only masked bits in
  one channel. Dispatch capture format notifications from `receive`
  or `pop` through `signal`. A failed start can leave registration
  active. On confirmed rejection retry or stop to release it.
- For speaker protection supply the calibrated VI capture path, select
  `EventKind::speaker` from the AFE version and register `Events` once.
  Dispatch the DC bit mask with `report` and take protective action in
  the host. Unregister before releasing the feedback path. Each lease
  also checks the APR route, generation and nonzero token. Drain
  pending and saved notifications before reusing an endpoint on peers
  that send token zero.
- `FrontEnd::timing` returns signed drift and a sample timestamp in
  microseconds. Restart synchronization if the resync flag is set.
  `adjust` controls a shared PLL on AVS 2.9 branch 3 with AFE API 10
  or later. The caller owns clock names, correction limits, feedback
  policy and arbitration with other consumers.

## Auxiliary PCM

`auxiliary::Controller` follows
[msm-dai-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-dai-q6-v2.c)
for the six physical PCM pairs. Use one controller for the pair across
playback and capture. Supply the selected 8 or 16 kHz profile to
`auxiliary::Plan::new`. `endpoint` checks the slot selection against
the pin timing when both clocks have a common provider.

The first `start` acquires two clock votes and starts both ports,
RX first. The second direction shares that exact configuration. A
rejected first open can be resumed with the same arguments or unwound
with `stop`. The last `stop` closes both ports and releases each clock
vote. A failed stop retains its remaining leases for retry. V2 issues
two service votes on one clock ID, including a zero-frequency gate
for an external bit clock. Legacy firmware receives a clock parameter
on each port. Keep the hardware mux exclusive with TDM on the same
bank. Use `after_reset` after resetting the APR controller.

## MI2S and TDM

`serial::Plan::mi2s` selects the MI2S mode for an SD0–SD7 mask. One
or two channels use a single pin. Larger channel groups use two channels
per pin. Clocks follow [holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/holi.c), including 32 clocks per
slot for either 24-bit sample format. The selected pins all see the
same BCLK. `serial::Tdm::plan` derives a physical mask and channel byte
offsets for one TDM data pin. Offsets follow
[msm-dai-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-dai-q6-v2.c). Slot order may differ from
channel order. Check the return path with `Plan::duplex` and the
attached codec endpoints with `serial_audio::Link`.

For a regular interface with lane selection, send `Extra::TdmLanes`
through `FrontEnd::option` while stopped. A group uses the ID from
`Port::tdm_group` with `GroupConfig::Lanes` instead. Both masks can
select any of 16 lane bits. The caller supplies any aggregate group
geometry and the per-port slot assignments for multi-lane operation.

Use `serial::BitClocks::serial` with `set(true)` before configuring
the port, then `set(false)` after stop. For S/PDIF, `BitClocks::spdif`
derives both playback votes or one capture vote with a caller-supplied
receiver frequency, following [msm_spdif_set_clk](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/qcs405.c).
An explicit clock descriptor is also accepted by `BitClocks::new`.
Keep the votes active through port stop. The host provides any
additional fractional-rate clocks. `FrontEnd::serial` programs
the AFE and selects the 32-entry offset table on API 3 and newer.
Older firmware accepts up to eight mapped channels. Both messages
are validated before publication. Configuration is complete after
both acknowledgements. With multiple logical ports per interface,
the caller configures and enables the `afe::Group` and any lane routing
around the individual port operations. Pin multiplexing, pairing and
shared clock ownership stay with the host.

## Integrated codec DMA

Select a physical `afe::CodecDma` group. For an active
[Bolero](../bolero) path, use `receive_dma`, `capture_dma` or
`echo_dma` to obtain the active channel mask, count, width and rate.
Supply that mask and the corresponding `afe::Media` to
`FrontEnd::codec_dma`. The helper checks the downstream DAI's channel
capacity, sample rate and format before making any changes. A nonzero
alignment selects the firmware placement before timing configuration.
A rejection leaves the front end idle. Reconfigure before starting.
A zero alignment omits this parameter. Keep codec paths powered through
the AFE stop. The host controls physical routing, analog settling and
mute sequencing.

## SlimBus

Use `afe::slimbus::port` to select a multichannel endpoint, provide the
same shared channels and sample timing to the bus owner and the AFE, then
configure and start the port. The host activates the physical stream before
data transfer and retires it after the AFE stops. Playback uses the RX
matrix. Capture uses TX. SCO, FM and split stereo can use different maps.

For hardware microphone activity detection, initialize the global codec
with `Client::slim_codec`, supplying a packet budget inclusive of APR.
The client validates all register batches before sending any. Supply
`Extra::SlimSlave` with assigned device addresses and ports, then enable
`Extra::Detection` on the capture port. Disable the detector before
teardown. Reprogram the full configuration after a DSP restart.

### Bluetooth offload

Build a [Q6 compressed program](../../../spec/q6) from a SlimBus port,
the negotiated codec and separate PCM timing. Bind it to
`bluetooth::Bluetooth`. Open the matching physical channel before
`start`. On AVCS API v5 and later the driver waits for state 5, then
acquires firmware module handles and applies each codec parameter
before enabling the AFE port. Earlier APIs use preloaded modules.
Channel IDs remain under the caller's control. Use `channel_mode`
to change mono routing on supported encoders.

A rejected stage retains all previous acknowledgements. Retry `start`
or release partial configuration with `close`. If stop or unload is
rejected, retry `close` before opening another path. A malformed
module table or lost published command requires a DSP reset. After
resetting the controller call `Bluetooth::after_reset` before reuse.
The caller supplies compatible profiles, physical channel ordering,
DSP firmware, codec availability and any required authorization.

The [radio integration](../../bluetooth/btfm-slim/tests/stack/offload.rs)
pairs LDAC playback with an 8 kHz feedback channel over live BTFM,
NGD and BAM drivers. Both directions use the same communication
instance. The test checks the physical SLIMbus channels against AVS
timing while an independent stereo FM reservation is active.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Correlation, epochs, alignment, ring arithmetic | T1/T3 | Twenty Kani harnesses and randomized push-mode capture against a FIFO |
| Services | T2 | Simulated APR endpoint, out-of-order periods, partial opens, calibration, underruns, lost responses, saturation, cancellation and complete routed playback with removal at 40 packet accesses |
| Gapless | T2 | Three-track reuse, concurrent rendering and DMA, PCM frame changes, delayed and cancelled holds, rejected markers, reset recovery and removal at 42 packet accesses |
| Loopback | T2 | Signed clock readback and adjustment, calibrated sidetone, PCM forwarding, transcode routing, partial retries and removal at 70 packet accesses |
| AFE proxy and DTMF | T2 | Three simultaneous host ports, pacing, capture handback, malformed completions, timed and continuous tones, DMA ordering and removal at 32 packet accesses |
| Digital ports | T2 | Display fallback, dual S/PDIF receivers, IEC status, VI flags, drift and clock reset, cancellation and removal at 44 packet accesses |
| Auxiliary PCM | T2/T3 | All six hardware pairs, users, internal, external and legacy clocks, randomized slots, cancellation, retry and removal at 64 packet accesses |
| MI2S and TDM | T2 | Regular and group lane mask targets, bit clocks, legacy and extended maps, mismatch recovery and removal at all 16 clock, configuration and streaming packet accesses |
| Codec DMA | T2 | Four simultaneous playback, capture, echo and VA interfaces over live Bolero paths, data alignment, preflight rejection and removal at 12 packet accesses |
| Clock provider | T2 | LPASS manager, LPI and Bolero integration with clock and mux checks, fallback, rejections and resets |
| Bluetooth offload | T2 | AVCS module acquisition, legacy fallback, partial setup, rejection, cancellation, reset and removal at 101 MMIO accesses through GLINK |
| Transport and DMA | T2 | APR, GLINK, SMEM and IPCC integration through period completion, fence and sync audits, exact DMA traces, removal at 75 shared, 80 playback and 94 paired-bank MMIO accesses |

Use `qcom_dsp_dma_model::v500::audio` from the
[translated service fixture](../../platform/qcom-dsp-dma/model/src/v500.rs)
with a dedicated service simulation and
the permissions for each firmware buffer. It acquires tagged
`qcom_dsp_dma` loans, verifies each page against SMMUv2 v500 ECATS
and the model's page walk, and routes payloads through that snapshot.
The client must quiesce before returning. The fixture then withdraws
the route and verifies translation faults at both ends of each released
loan. A test checks cross-page playback and capture, including a lost
unmap reply and reset before memory recovery.

135 native tests cover the service and transport paths. The Bluetooth
setup, future checks, SlimBus cases and GLINK removal sweep also
pass under Miri. The
[duplex test](../bolero/tests/links.rs) connects two codec DMA front
ends to ADM and ASM, enables Bolero and WCD937x paths over SoundWire,
and restarts the whole stack with capture DMA outstanding. The
[voice integration test](../q6voice/tests/restart.rs) adds 261 MMIO reset
and removal boundaries across concurrent CVD and AVS calls sharing an
APR edge and reusing fresh mappings. The WASI example records and replays a period through separate
sessions. Debug x86-64 future sizes in bytes with a thread-safe packet
queue and host DMA are 856 for start, 672 for command, 1096 for
clock gating, 1152 for AFE configuration, 1120 for codec DMA,
928 for serial clocks, 1312 for auxiliary start, 992 for auxiliary stop,
840 for display, 784 for timing, 760 for PLL adjustment or event registration,
720 for unregister, 904 for S/PDIF start, 728 for status, 784 for S/PDIF stop,
1112 for serial setup, 1256 for proxy open, 792 for proxy close, 728 for tone control,
848 for sidetone, 816 for loopback open, 904 for loopback run or close,
848 for loopback routing, 704 for a matrix clock query, 744 for a mixer
parameter, 872 for transcode open, 1112 for paired PCM configuration,
848 for transcode close, 1008 for SlimBus codec setup,
1224 for Bluetooth start, 760 for live channel mode, 784 for Bluetooth close,
776 for routing, 1136 for
PCM open, 824 for aptX configuration, 976 for shared open, 880 for shared flush, 240 for position, 856 for run, 824 for
drain and 848 for stream close. Gapless futures measure 1200 for open,
1264 for next, 864 for cancel, 904 for run, 856 for pause or drain,
936 for promote, 872 for retire and 888 for close. The Criterion target covers playback
submission and completion. No benchmark measurements.

## Known gaps

The model emulates protocol state and DMA movement. It does not run DSP
algorithms or decode audio. Host policy owns boot, reset, signed images,
calibration, service and topology selection, mixer controls, synchronized
routing changes and real-time scheduling. Use [q6voice](../q6voice) for voice sessions and [q6listen](../q6listen)
for keyword detection and look-ahead capture. Vendor-specific processing
extensions require separate service clients.
Verification has used simulation only.
