# WCN Bluetooth and FM SLIMbus ports

`halos-btfm-slim` owns the radio's ported generic device (PGD) and
interface device (IFD). It programs the vendor port registers and
controls the matching channel reservations through `slimbus::Manager`.
The crate has two runtime dependencies, `hw` and `slimbus`.

| DAI | Peripheral ports | Rates (kHz) |
| --- | --- | --- |
| FM capture | 1 and 2, or 5 and 4 on Cherokee 3 | 48 |
| SCO capture, including optional feedback | 0 | 8, 16, 44.1, 48, 88.2, 96 |
| SCO / A2DP playback | 16 | 8, 16, 44.1, 48, 88.2, 96 |
| Split A2DP playback | 17 | 48 |

Linux references are `drivers/bluetooth/btfm_slim.c`,
`btfm_slim_codec.c` and `btfm_slim_slave.{c,h}`. The radio uses
16-bit samples and the undefined SLIMbus data field. The NGD manager
selects pulled transport for fractional source channels and pushed
transport for fractional sinks (`drivers/slimbus/slim-msm-ngd.c`).
Fractional playback disconnects its port before removing the channel.
Every other port goes with its channel: a disconnect on top of that shuts
it until the radio is reset (seen on a WCN3988).
FM uses a stereo reservation even when only one sample is consumed.

## Integration

1. Power the radio and obtain the HCI SoC identity. Select the silicon
   with `Variant::for_soc` or provide a known variant. Supply both
   elemental addresses and five distinct shared channel IDs. The DSP
   and peripheral must use identical assignments.
2. Start the bus manager. `Controller::start` resolves both logical
   addresses and reads the IFD revision. With Linux timings each
   address can take 100 ms. Ordinary register requests have two extra
   attempts after device errors. Lost devices, ambiguous timeouts and
   interrupt clear writes are never retried automatically.
3. Pass `Channels::for_dai` to the DSP front end. `open` programs each
   vendor port before connecting it, then activates the complete group.
   `Params::FEEDBACK` reserves the 8 kHz SCO transmit path. Apache
   waits 200 ms before reopening an affected path.
4. Poll `interrupts` on the bus worker. `port_status` reads a leaf
   source and `acknowledge` clears the supplied snapshot. A failed
   clear requires a new snapshot.
5. `pause` and `resume` keep one reservation. `suspend` pauses all
   active paths. `wake` resumes just those paths after a retained bus
   wake. If the bus lost its reservations, reset both endpoints before
   `after_reset` and repeat enumeration.
6. Stop sample traffic before `close`. A partial or cancelled path
   change keeps its ownership in `pending`. Settle any outstanding
   manager request, then close that path or `stop`. Retry failed
   shutdown before releasing the bus and radio power.

For an NGD satellite, `Controller::pending` identifies the interrupted
radio path. Use `slim_ngd::Controller::pending` to check the underlying
message queue separately. Drain a published transaction before trying
to close the path. If the queue cannot recover, stop or isolate both
BAM pipes before releasing descriptor or data storage. Reset the
radio and manager before forgetting any remaining port reservations.

For compressed audio, negotiate the codec externally and supply
matching [Q6 audio](../../sound/q6audio) programs for each active
direction. The [offload test](tests/stack/offload.rs) pairs an LDAC
encoder and a feedback-only depacketizer. The playback transport
uses 44.1 kHz single-channel slots for an 88.2 kHz stereo PCM input.
It checks communication keys, rates, channel IDs, transport timing
and port direction before stopping the AFE and closing both paths.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | no_std, bare metal, wasm32, clippy and docs |
| T1 | Shared channel uniqueness, rates and formats, two properties |
| T2 | Port ordering, masks, retention, interrupt races, delays, cancellation, removal, lost requests and responses |
| T2 | Real NGD and BAM over simulated DMA, DSP AFE configuration, register and fence audits and 600 MMIO removal boundaries |
| T2 | 36-bit SPS FIFOs and messages, consumer and producer stalls, retained and interrupted suspend, reset cancellation and corrupt receive writeback |
| T2 | LDAC over fractional A2DP with 8 kHz feedback and FM active, checked against both Q6 AFE directions over 1020 MMIO accesses |
| T3 | Kani proofs for shared channels, samples and physical port configuration |

[DMA audits](tests/audit.rs) reconstruct every successful descriptor
handoff across FIFO wraps. They check payload and descriptor sync ranges,
doorbell ordering, cursor acquisition and receive data before repost.
The NGD stops before BAM teardown. A cancelled pipe reset retains the
QMI vote until both pipes finish. The tests reject a corrupt producer
address before touching the receive payload.

23 native tests and three Kani harnesses. Miri uses four cases per
property. The WASI demo runs voice
playback with FM capture, retained sleep and teardown. The Criterion
target compiles. No benchmark numbers recorded.

| 64-bit debug future with radio model | Bytes |
| --- | ---: |
| start / open | 344 / 544 |
| pause / resume | 408 / 408 |
| interrupts / acknowledge | 320 / 272 |
| suspend / wake | 480 / 480 |
| close / stop | 552 / 624 |

## Scope

The host owns RF configuration, HCI control, clock and reset providers,
DSP session and sample buffers. The model checks vendor writes and
manager commands without simulating the RF path or sample stream.
No physical hardware validation.
