# halos-qcom-memshare

Qualcomm dynamic heap memory service over QRTR, with exclusive VM
ownership transfers through SCM. References are the
[downstream memory server](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/memshare/msm_memshare.c),
[client data structures](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/memshare/msm_memshare.h) and
[QMI v1 schema](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/memshare/heap_mem_ext_v01.c).

## Host contract

Register the service at `wire::SERVICE`, `wire::VERSION` and
`wire::INSTANCE`. Supply an authorized endpoint, client ID, processor,
remote VM and size limit for every `Profile`. The endpoint must identify
a trusted peer. The host protects the router against address reuse
and drains old messages before rebinding. A zero capacity permits
queries only. Provide physical DMA addresses and a 192-byte or larger
SCM scratch area aligned to 64 bytes. The heap must be disjoint from
the scratch area, live buffers and any other DMA user. Use `Fixed`
for preallocated regions or implement `Pool` for dynamic allocation.

`Controller::start` allocates boot reservations. `service` processes a
single inbound message or resumes an interrupted operation. A dedicated
worker can use `wait_request`, `answer` and `flush` separately. Reserve
`wire::MAX_REQUEST` receive bytes to support full address arrays.
Backpressure retains the encoded response and the requesting peer.

## SM8850

`Client::shared` keeps the host in the owner list while the modem has the
memory, for `qcom,shared` clients (IDs 5 to 8). The `shared` method of
the controller lends that memory to the GLINK endpoint that receives into
it. `offer` sets the size of a client with `qcom,dynamic-size-feature`.
All seven clients of the board belong to the modem, VM 15. GPS and FTM have no
memory, so use a zero capacity. The board has no guard pages. The QMI
service did not change. References are the
[memory server](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850)
in `drivers/soc/qcom/memshare` and `drivers/rpmsg/qcom_glink_memshare.c`
of the SM8850 kernel.

## Allocation and restart

Each client receives one contiguous region. The server caps the
initial request at its configured maximum. Repeated requests reuse
the established block and echo the new sequence. A VM grant covers
whole pages, including zeroed padding, with read and write permission.
An optional trailing guard page stays host-owned. The QMI response
reports only usable bytes. Release requires a matching owner and the
exact issued block. Only a confirmed SCM handback permits clearing
and recycling a buffer.

Boot and retained regions survive explicit free and processor restarts.
Dynamic allocations expire on a validated free or when unused by the
new processor generation. Call `before_shutdown` after fencing old
requests, then `rebind` as needed. Run `after_powerup` once the new
firmware has requested the leases it intends to keep. Quiesce active
remote users before final `stop`. A secure transport failure freezes
the server until an independently confirmed ownership result is supplied
to `resolve`. Preserve the client table, heap and scratch through this
recovery. Crash dump collection and client authorization policy stay
in the host.

Keep one table per transport edge. A changed boot generation or a
removed socket retires the entire edge. Call `lost` explicitly for an
out-of-band loss. No queued reply or unissued memory grant can reach a
replacement peer. Resolve uncertain ownership first and call `disconnect`
for the pending peer. Fence every processor served by this socket with
`before_shutdown`. `retired()` then clears and a fresh transport can
serve the requests needed to reconcile retained allocations. A single
service withdrawal on a surviving edge uses `disconnect` for that peer.

## Verification

| [T1 properties](tests/controller.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Bounded allocation | Region lending and peer restart | Padding and region isolation |

24 tests cover shared clients, offered sizes, packed messages, sender and extent validation,
allocation failure, preallocation, zeroing, guards, retries, forced
disconnect, interrupted ownership changes and restart reconciliation.
Removal tests cover six datagram attempts, six secure conduit accesses
and 70 register accesses through the QRTR, GLINK, SMEM and IPCC stack.
A GLINK reboot with an allocated but unpublished block adds 85 removal
boundaries. The monitor and transport paths audit DMA synchronization
and fences. Six Kani
harnesses check VM IDs, layout rounding, overlap and empty reservations.

Debug x86-64 Send futures with host DMA and a scripted monitor use 544
bytes for start, 296 for wait_request, 776 for service, 688 for answer,
232 for flush, 536 for after_powerup and 528 for stop. A
[WASI example](model/examples/qcom_memshare_wasm_demo.rs) allocates
and frees a synthetic buffer. Criterion targets are compile-checked.
Hardware memory protection, remote firmware and latency have only
been exercised in models.
