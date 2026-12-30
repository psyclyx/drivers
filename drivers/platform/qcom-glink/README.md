# halos-qcom-glink

Qualcomm GLINK native v1 channels on SMEM or word-only RPM message RAM.
The wire format, version exchange, channel handshake, receive buffer
credits (intents) and read notifications follow
`drivers/rpmsg/qcom_glink_{native,smem,rpm}.c` in LineageOS OnePlus
SM4350 revision `98a38783f42f5588bf00cd933e299aedc589bc10`, and the same
files with `qcom_glink_spss.c` in the OnePlus SM8850 tree (Linux 6.12).
Between the two the frames, FIFO rules and waits are the same. The OnePlus
15 uses SMEM edges for its modem and DSPs and one `spss` edge. Its tree has
no RPM edge.

## Ownership

Select the IPCC signal and SMEM target outside the driver. Supply named
channels with borrowed receive slots, the maximum number of remote intents
and optional transmit staging space. Start the edge with `start_smem`
followed by `wait_fifo`, or with `start_rpm`. The RPM takes one VERSION
per reset, so a later owner uses `resume_rpm` and `adopt` instead. Request individual channels
and service incoming opens with `pump`. The bounded `connect` helper waits
for both sides of the open handshake.

The secure processor (`spss` edge) has both FIFOs in one SMEM item and
finds it through two registers. Use `start_spss` with a mapping of those,
without `wait_fifo`. After it has gone off, `rewind_spss` clears the
positions of both sides.

A 6.12 peer can offer receive intents of zero bytes and ask for one. They
belong to the zero copy feature, which is not offered here. The offers are
ignored and the request is declined.

A channel port implements `ipc::Packet`. Pump the edge after a successful
enqueue until idle, including when the message spans multiple fragments.
Release receive slots by draining packets. Take the IPCC interrupt at
the mailbox, then dispatch in owner context. Stop traffic and invalidate
old channel state on remote restart. The host provides coherent mappings
and handles external processor boot.

A peer takes one VERSION per boot. An owner that may be replaced while the
peer runs on, such as a service that is started again, gives the controller
an SMEM item of its own with `keep_in`. Both sides' agreement is then
written there after each settled frame, in two copies of which the newer
good one counts, and the next owner continues with `resume_smem`. A message
that the last owner had taken and not read is lost, and its buffer goes back.

Each new edge negotiation advances the controller's `generation`.
Channel ports expose the same value through `ipc::Packet`. A channel
close or service withdrawal within a boot still requires explicit
handling. Discard client bindings on controller replacement because a
new controller starts numbering again.

The model fixture provides `exercise` and `restart` for clients over a
full GLINK, SMEM and IPCC stack. The latter runs across a confirmed
remote reset and the original FIFO allocations, with new intent credit
and no surviving responders. A 75-access sweep exercises interrupted
fragmented traffic, queued replies and renegotiation. Use `boots` when
a test fixture needs to support both one and two boots.

## Verification and limits

[T1 properties](tests/prop.rs) cover FIFO wrap and frame size.
[T2 model tests](tests/) cover SMEM and RPM channel traffic.
[T3 Kani proofs](src/proofs.rs) cover cursor deltas and header fields.

| Component | Evidence |
| --- | --- |
| Framing and wrap | Independent property tests, Kani for headers, cursor arithmetic and frame length |
| Shared memory | Modeled TCSR and IPCC, late FIFO, simultaneous APR and router channels, multi-fragment traffic across wrap |
| Flow control | Single-use and reusable intents, requests, denial, partial publication, read notification and close |
| RPM | TOC bounds, word accesses, odd packet lengths, stalled reader |
| Secure processor | The model finds the FIFOs from the registers and the sizes in the item, traffic around both, item of another size, rewind |
| Kept edge | Forty owners in a row over one peer, an owner that ends between a frame and its record, either copy damaged at each word |
| Removal | MMIO sweep at each of 54 SMEM, 31 SPSS and 110 RPM accesses |

The x86-64 debug sendability fixture reports 592 bytes for `start_smem`,
616 for `wait_fifo`, 352 for `connect` and `close`, and 296 for `flush`.
The model includes a WASI example. A protocol peer installed through
`Peer::respond_with_bus` receives the simulator context and the full
reassembled datagram. DMA descriptors and audio buffers can share the
simulated bus with the GLINK queues. `Peer::respond_many` sends a reply
and indications in order. Excess datagrams wait for receive credit and
use the same fragmentation as single replies.

Criterion covers the data path. The transport is bounded by caller
storage and covers native GLINK v1 only. Zero copy is not implemented.
Real firmware compatibility and physical interrupt timing need hardware.
