# halos-q6

Qualcomm Audio Voice Services payloads carried by APR. The wire
definitions follow [apr_audio-v2.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/apr_audio-v2.h)
and the packed messages in
[q6core.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6core.c),
[q6afe.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6afe.c),
[q6adm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6adm.c) and
[q6asm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6asm.c).

`Command::encode` writes a single little-endian payload and reports its
service, source and destination ports, opcode and reply type. The APR
caller owns tokens, envelope construction, reply dispatch, memory and
ordering. Discard the output on failure. Check the status returned by
the service before using any handles or metadata.

| Module | Operations |
| --- | --- |
| `avcs` | ADSP state, firmware and service API discovery, custom topologies |
| `memory` | Shared region lists, map replies, handles and unmap |
| `afe` | LPASS votes, clocks, codec DMA, I²S, TDM groups, USB, HDMI, DP, S/PDIF, module events, proxy, serial and internal ports |
| `adm` | v5, v6 and v8 COPP sessions, matrix routing, ramp and mute |
| `asm` | Stream setup, bridge and codec commands, buffer completions, ring positions, timing and volume |
| `voice` | MVM, CVS and CVP commands, calibration, in-band and shared vocoder packets, PCM taps and source tracking |
| `lsm` | Wakeup, topology and staged sessions, sound model parameters, detection and look-ahead audio |
| `pcm` | Signed PCM v2 through v5 and up to 32 channel positions |

Use `Layout::Instances` when the peer supports instance IDs. Supply
in-band data with `Parameter` or a packed batch. Out-of-band data uses a
service-specific map handle and a range inside that mapping. The caller
must verify containment, pin the memory and keep it mapped until the
peer stops using it. `afe::Config::linux` preserves the downstream
zero-padded union size. Set `padded` explicitly for another build or
use `None` for an exact parameter size.

This crate leaves calibration, topology content, supported rates, clock
sources, endpoint assignment and processing policy to the caller.
`Raw` and `asm::Format::Encoded` carry extensions. Voice call signaling,
listen model content and kernel IPC drivers are outside its scope.

`afe::CodecDma::port` maps speaker, voice activation, receive and
transmit interface indices to the 22 AFE codec DMA identifiers.
`Port::codec_dma` decodes these names. The optional
`CodecDma::linux` constructor enforces the per-interface sample rates,
channel capacities and formats in
[msm-dai-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-dai-q6-v2.c).
Masks can be sparse and must have one bit per channel. Use
`Extra::Alignment` for a data alignment request prior to port setup.

`afe::slimbus::port` maps multichannel indices and direction. Use the
same ordered shared channel IDs in the bus allocation and
`Interface::Slimbus`. Device indices are zero or one. Each channel must
be unique and in the 128 through 255 shared range. `Profile::commands`
constructs global codec page, field, slave and initialization messages.
Pass the APR transport budget minus its header. `Extra::SlimSlave` and
`Extra::Detection` carry hardware activity detection controls. The bus
owner supplies logical addresses, channel allocations and port maps.

For compressed Bluetooth, build an `afe::offload::Program` from a
SlimBus transport, PCM media and negotiated codec profile. Playback
selects SBC, AAC, classic or HD aptX, Adaptive, Adaptive Speech, CELT,
LDAC or LC3. Capture supports SBC, AAC, Adaptive, Adaptive Speech,
LC3 and the feedback-only links for LDAC and Adaptive. Use a matching
feedback instance in both directions. The encoder receives quality
reports. The decoder transmits them. An optional `Presentation` carries
the settling mode and up to four SSRC offsets.

Send `transport()` first. Core API v5 or later uses `avcs::modules`
before `controls()`. The AVCS structures follow
[q6core.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/q6core.h).
Keep the full module descriptors through unload. The control iterator
preserves repeated IDs and emits exact byte counts. Validate each command
before programming the port. The LC3-enabled ABI uses a 200-byte encoder
union, a 137-byte decoder union and distinct 32-bit codec location and
64-bit packet stream masks. A separate compilation of the reference
declarations verified the sizes. A one-time differential test with
zeroed unions matched 29 C and Rust payloads byte for byte. Adaptive uses its own negotiated
bitrate table, avoiding the overlapping LDAC union member read in
`q6afe_send_enc_config`. AFE AAC uses an in-stream PCE when required.
Use `asm::Format::AacPce` for explicit in-band decoder setup on ASM.

Use `Extra::Iir` to send filter enable and coefficients together.
Supply the calibration module ID, pregain and raw 22-byte records for
five through ten stages. The encoder inserts odd-stage alignment padding.
`Extra::Sidetone` batches per-path gain before the routing command.
The downstream framing comes from `afe_sidetone_iir` and `afe_sidetone`.
Select physical AFE ports for references. The virtual 0x6001 name is
resolved by the host's routing policy.

`asm::Bridge::pcm` uses the loopback command in legacy mode and a
v2 PCM transcode link in low latency mode. `asm::Bridge::decoder`
targets a v3 PCM sink. The transcode command supports PCM v2 or v3
on either side. Only legacy latency accepts compressed formats.
The downstream 32-bit PCM extension follows
[msm-pcm-loopback-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-loopback-v2.c). Use 16 or 24 bits on peers without this extension.

`asm::sync` uses the matrix-specific fixed v1 parameter headers even
when stream processors accept instances. The render windows and
session time are signed microseconds. Keep the timestamp flag separate
from the timestamp value. The ABI comments describe a set high bit as
valid while the downstream callback logs a warning for a set bit.

`Port::serial_clock` resolves internal and external LPASS bit-clock
IDs for MI2S, TDM and AUX PCM. The two directions of a physical pair
share a clock. TDM logical streams also share the ID of the
corresponding PCM bank. `Aux::port` resolves both physical directions.
`Pcm::linux` checks one-based slots against the downstream mono DAI
and its 16-bit slots at 8 or 16 kHz. `Pcm::check` covers the general
wire format with up to four channels.

`Port::tdm_group` resolves the group ID for a TDM interface and
its direction. `Extra::TdmLanes` writes a nonzero 16-bit lane mask
using the port header and audio device module. `GroupConfig::Lanes`
selects the global group module for a group ID or the port encoding
for a regular TDM port. Both legacy and instance parameter layouts
preserve arbitrary active lane positions independently of the slot map.

`afe::Display` ties the CEA channel allocation and HDMI packet
sample mask to the selected display stream. Program the indices before
the padded interface. The caller validates the connected sink and
configures the transmitter. The defaults follow
[msm-dai-q6-hdmi-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-dai-q6-hdmi-v2.c)
and [msm_hdmi_codec_rx.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/msm_hdmi_codec_rx.c).

`afe::spdif::Setup` writes the 76-byte port configuration used by
[msm-dai-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-dai-q6-v2.c).
It requires one of the seven DAI rates from 32 to 192 kHz. Use
`Interface::Spdif` for peers expecting the standalone 20-byte timing
parameter, which also supports 22.05 kHz. For playback send
`spdif::Update` before start. The downstream driver uses the deprecated
clock parameter ID and status minor version zero. `Status::linux`
selects that format and channel A bit 2. Choose `Dialect::Standard`
to use the documented status ID and version one instead.

`afe::Subscription` registers format events for S/PDIF capture or
speaker DC events for a VI capture port. `ModuleEvent::parse`
validates the declared length, module, instance and every channel flag.
AFE API 9 selects the variable length v4 speaker payload. Older APIs
use v2 with two fixed channels. `Timing` measures accumulated device
drift against the AV timer. `Adjust` sends a signed parts-per-billion
PLL correction or a reset to the AFE service. Check `Adjust::supported`
against the AVCS build and AFE API before sending it.

`afe::ProxyDai::from_linux` resolves the three host-facing virtual
endpoints. Playback writes to the first TX port. Capture reads from
either RX port. The complementary mixer DAIs have no host callback.
`ProxyDai::linux` uses the intersection of the v1 wire constraints
and [msm-pcm-afe-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-afe-v2.c).
Each period carries whole 16-bit samples at 8, 16 or 48 kHz. The maximum
channel count is eight for playback and six for capture. Watermarks
measure filled and empty space independently. A zero value disables
only that threshold.

`Tone` converts ASCII keypad symbols to and from ITU frequency pairs.
`afe::Dtmf` targets one playback port and follows
[msm-pcm-dtmf-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-pcm-dtmf-v2.c).
A finite request lasts 1 through 65534 ms. A duration of `u16::MAX`
is continuous. Pass no pulse to stop. The same tone type represents
CVD receive events.

AAC encoding follows [aac_in.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/codecs/aac_in.c)
for ADTS, LOAS, ADIF or raw framing. The encoder accepts native,
mono or stereo channel configuration. BSAC and LATM are decode-only.
For raw AAC with a program configuration element, use `asm::Format::AacPce`
with channel configuration zero and a bit length excluding padding.
With `Codec::Aac` the element remains in the stream. Either FLAC
frame-size bound may be zero for unknown. `codec::Control::AptxAddress`
expands the six little-endian HCI bytes into three separate LAP, UAP
and NAP words following `aptx_dec_bt_addr_cfg`.

`asm::gapless::Track` selects a decoder for two streams in the same
session. PCM, MP3, AAC, AC-3, E-AC-3 and FLAC support the handoff
protocol in [msm-compress-q6-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-compress-q6-v2.c).
`Decoder::delay_ms` computes the additional hold from the original
track's sample rate and frame size. Use `Marker` only after EOS on the
retiring decoder. Its zero-byte WRITE_V2 preserves the mapping address
and handle with all other fields cleared. Regular DMA transfers still
require a positive byte count.

Voice service IDs and packed structures follow [q6voice.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/q6voice.h)
and the sequence in [q6voice.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6voice.c).
Use `voice::Command::route` for the service, opcode and reply and
`voice::Command::write` for the exact payload length. In particular
CVD structures containing a byte flag can have an odd length. The
caller must retain a separate descriptor for each outstanding physical
mapping command. `voice::Command::Map` selects the Linux read/write
mask. `MapWithAccess` sets the two DSP permission bits explicitly with
`voice::Access`. The packed access word starts at byte 15 in either
variant. New handles arrive via the source port for session
creation and the first payload word for a memory mapping. The normal
voice paths do not require the RTAC parameter query interface.

The Listen Stream Manager follows [q6lsm.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/dsp/q6lsm.h),
[q6lsm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/dsp/q6lsm.c)
and [msm-lsm-client.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/msm-lsm-client.c).
`lsm::Request` selects the special memory and topology ports where
needed. For mapped parameters, `lsm::Layout::prefix` writes the header
without copying sound model data. V1 uses the original 16-bit length.
V2 retains the header offsets and supports 32-bit lengths. V3 adds
instance IDs. Match read completions against their submitted
`memory::External` using `lsm::ReadDone::check`. The caller owns DSP
status handling and detection policy.

112 native tests cover wire vectors, truncated inputs, byte ordering,
parameter versions, mapping boundaries, stream IDs and data replies.
Thirty-five Kani harnesses cover AVCS module replies, LC3 masks,
AAC bit counts, Bluetooth addresses,
gapless stream pairing, marker completions, serial clock IDs, slot masks, device timing, DC channel flags, display channel layouts, signed mixer windows, IIR bounds, keypad tones, proxy port geometry, MI2S groups, service counts, port and
codec DMA names, containment,
capture bounds, two codec round trips, DMA masks, SlimBus channel mapping,
CVD descriptor aliasing, page separation, packet extent, ramp bounds, listen tokens, detection padding,
look-ahead range checks and parameter length width.
No hardware execution.
