# halos-qcom-smp2p

SMP2P v1 and v2 interprocessor state signaling over Qualcomm SMEM and IPCC.
Supplies named 32-bit output registers, dynamic subscriptions, per-bit
rising and falling masks, retrigger, feature negotiation and two-phase
restart acknowledgments. Reference code is
`drivers/soc/qcom/smp2p.c` in LineageOS OnePlus SM4350 revision
`98a38783f42f5588bf00cd933e299aedc589bc10`.

## Ownership

The host supplies SMEM processor and item IDs independently of the IPCC
route. Bind a sender, register input names, and pass the ordered output
entries to `start`. Use `poll` to discover the incoming table when the peer
comes up. `connect` is an optional bounded wrapper. Once connected,
dispatch an IPCC interrupt through `on_irq`, then take the latched pins.
Use `port(&mut smem, input, output)` to lend a single pair of entries to
an `ipc::Signals` client. `take` polls for late publication and consumes
only the selected watch. Use `take_masked` or `port_masked` to share a
word across clients. An update cannot modify bits outside the loan.
Use `input(&mut smem, index, read_mask)` for a receive-only loan,
including configurations where the application processor has no
outbound entries. This port rejects every update, even an empty mask.
The model's `fixture::World` publishes independent inbound state
through the SMEM, TCSR and IPCC models for client integration tests.
Output updates preserve unrelated bits and only signal a change.
Stop all clients before a shared-memory reset.

## Version 2 and early peers

The SoCCP and the DCP of the SM8850 run before the application processor.
`Config::v2` reads what such a peer has published and answers in its version.
Signals that are up by then are levels: `value` has them, and `retrigger`
turns them into edges for a client that waits for one. After a restart of
a version 2 peer its standing signals count as edges again. A peer with a
newer version than the published table is ignored until it comes down to it.
References are `qcom_smp2p_alloc_outbound_item`, `qcom_smp2p_negotiate`,
`qcom_smp2p_check_ssr` and `qcom_smp2p_start_in` in the OnePlus SM8850
kernel. This is model-only.

## System sleep

[`smp2p_sleepstate.c`](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/smp2p_sleepstate.c)
uses a processor-awake output and a rising wake interrupt. Supply the
input mask to `sleep::Config::linux`, merge its `edges` into a watch
and bind the subscription and local output with `sleep::SleepState`.
`start` asserts the awake bit, even before remote startup. After
sampling the controller, dispatch `SleepState::on_irq` to extend a
wake hold. The default is 200 ms. The host enables wake routing.

Call `prepare` once before system suspend. A false result leaves
the processor awake. After a true result, keep checking `pending`
during late interrupt processing. For `qcom-lpm`, include a pending
wake in the committing CPU's interrupt mask. Call `resume` after
wake or abort. A wake during preparation remains latched through the
final check even when its timed hold has expired. Ordinary scheduler
idle does not change the processor-awake bit.

`sleep::Config::canoe` holds the processor awake on both edges.
`PowerState` keeps the record of the last suspend and resume in global SMEM
item 512, where the other processors of the SM8850 read it.

## Block message queues

[`smq::Queue`](src/smq.rs) implements the SMQ v1 transport in
[the downstream driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/rdbg.c).
Use an existing, firmware-approved uncached SMEM item with two equally
sized, eight-byte-aligned halves. Reserve a whole SMP2P output word.
After connection, pass the item, output index and caller-owned
`smq::Slot` array to `Queue::open`. The peer must advertise a v1
consumer. The driver runs no command interpreter or debugger and
provides no remote access or authorization service.

For a 16 KiB item, `smq::slots` reports 59. Each half has 59 descriptors
per ring. The transmitter reserves the final payload block and one ring
position. A message occupies consecutive 128-byte blocks, with the last
block padded with zeros. A short receive buffer leaves the frame queued.
The protocol stores no byte length within the last block. Derive that
length from the higher-level payload format.

Each send toggles the next bit of the dedicated output. After an incoming
edge, drain until empty. A full ring, unacknowledged reset, or fragmented
pool can block progress. Retry only within a caller-provided deadline.
Reconcile outstanding messages on a generation change and close the
queue before stopping SMP2P or remapping SMEM. The host supplies access
policy and exclusive ownership across restarts.

## Verification and limits

[T1 properties](tests/) cover signal edges and state encoding.
[T2 model tests](tests/) cover peer restart and suspend notifications.
[T3 Kani proofs](src/proofs.rs) cover entry offsets and output masks.

| Component | Evidence |
| --- | --- |
| Peer publication | Modeled processor, version checks, additions after negotiation, malformed tables |
| IRQ and restart | Independent IPCC, SMEM and TCSR models, concurrent lock contention and malformed IPCC signals, both directions of restart, masks, read-only ports without outbound entries and retriggering |
| [Version 2](tests/canoe.rs) | Peers up first, a restart, a version that has to come down and the power state record |
| System sleep | Shared masks, held and repeated requests, late suspend abort and wake replay with LPM and MPM |
| Bit arithmetic | Pin-by-pin property model and Kani proofs for masks, edges and entry offsets plus wake edges and hold expiration |
| [Message queue](tests/smq.rs) | Duplex transfers, wrap, reset, stale handles, bad releases and malformed descriptors. Kani checks layout, span bounds and ownership in a four-block pool. |
| Integration | DMA and barrier audits, 48-access removal sweep, WASI demo |

In a separate comparison against compiled C queue routines, 20,480
messages across five SMEM sizes matched payloads, padded lengths, block
choices and all four cursor positions. The [peer model](model/src/smq.rs)
also exercises backpressure, a fragmented pool and non-FIFO releases.

The debug x86-64 sendability fixture reports 536 bytes for `start`, 432 for
`poll` and 568 for `connect`. Criterion covers edge selection. No benchmark
timings are claimed. The protocol is level-sampled, so transitions between
samples may coalesce. The older syscon doorbell transport and physical
hardware timing are outside the modeled IPCC path.
