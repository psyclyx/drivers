# halos-qcom-rpm

## Scope

Qualcomm Resource Power Manager service on the `rpm_requests` GLINK
channel. Follows [drivers/rpmsg/rpm-smd.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/rpmsg/rpm-smd.c)
and [drivers/soc/qcom/smd-rpm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/smd-rpm.c).
Both legacy and packed headers are supported.

## Layout

`wire` encodes key/value requests and validates ID, service, lengths,
padding and error responses. `ctrl` serializes one transaction per
channel and implements `rpm::Rpm` over any `ipc::Packet` endpoint.
The caller supplies packet scratch storage and the sleep table. Give
GLINK enough staging space for any payload larger than its fragment.
`begin`, `submit`, `poll` and `complete` preserve an accepted request
across timeouts and cancellation. Only unsent messages may be cancelled.

`flush` waits for sleep ACKs. The interrupt-masked `try_flush` variant
leaves backpressured entries queued and reports the outstanding count.
Check late replies with `drain` on resume. After link loss, discard client
caches, reset the service and restore full votes.

## Transport restart

A GLINK port reports the boot of its parent controller. Borrowing a
`Bus` or calling `write` records that identity, including a sleep vote
that only changes the local table. For split transactions that may span
ports, call `bind` before the first `begin`. An endpoint without generation
reporting requires the platform to signal every restart explicitly.

A lost endpoint or a change of boot makes `retired` true. The driver
preserves pending and deferred requests for inspection and returns
`Gone` before accessing the replacement transport. Rebuild client
caches and call `after_reset` before restarting the service and replaying
the complete active and sleep state. A channel withdrawn within a boot
also requires explicit recovery.

## Verification

T1 and T3 cover service frames, ID wrap, packed instance and context
fields. T2 includes rejected requests, queue saturation, interrupted
flush, late replies, and active and sleep updates fragmented over actual
GLINK and RPM RAM models with IPCC. The [restart tests](tests/restart.rs)
exercise two GLINK boots, stale replies, unsent requests, and endpoints
that lose generation reporting. Seventeen tests include clean fence
and sync audits and 199 removal points. Three Kani proofs. Debug
x86-64 future sizes over the packet fixture are 328 bytes for write,
272 for complete and 344 for flush. The WASI demo submits bandwidth.
Criterion covers request packing and ACK dispatch.

## Known gaps

One synchronous request in flight. The platform handles wake routing,
interrupt masking and shared-resource policy. Sleep coalescing and
scratch space are bounded by caller storage. No hardware validation.

For late suspend, `Bus` implements `rpm::sleep::Votes`. The coordinator
can check outstanding acknowledgements, flush with a bounded packet
budget and detect new votes before posting the wake request.
