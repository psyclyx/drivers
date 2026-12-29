# halos-qcom-pdr

Qualcomm service domain discovery, subscription and restart over
two independent QRTR endpoints. See the downstream
[service locator](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/service-locator.c),
[notifier](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/service-notifier.c) and
[FastRPC consumer](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc.c).
On SM8850 (Linux 6.12) `drivers/soc/qcom/pdr_interface.c` has taken the
place of the first two, with the same services and messages. It waits
longer (`Timeouts::SM8850`) and does not wait for the reply to an
acknowledgement (`Notifier::without_ack_replies`). Its database query for
the reason of a failure (`SERVREG_LOC_PFR_REQ`) is not implemented.

## Ownership and behavior

Supply the locator's request and response buffers and a cache of
domain records. For a lookup reserve 81 transmit bytes. Publications
take up to 2446 bytes. A 32-record page takes up to 2396 receive
bytes. A lookup keeps a single database revision and total across
all pages. The client rejects truncated, contradictory and duplicate
entries. Select a result and resolve its instance using the QRTR
service registry. Allocate a separate listener for each domain.

Call `step` on incoming messages even during restart. The notifier
calls the consumer synchronously on each update, then queues an ACK.
Provision one receipt per outstanding update including the one being
acknowledged. The driver can acknowledge intermediate states while
the primary restart exchange is blocked. Queue exhaustion, collisions
and rejected ACKs require recovery. Cancellation retains pending
requests and receipt tokens. Use `finish` to resume. Unregister
before stopping. For a forced disconnect, call `disconnect` with the
root cause and invalidate the old endpoint before reconnecting.

The host manages service authorization, transport recovery, resource
teardown and the choice of domains affected by a root failure. The
driver does not infer these from the text of a domain path.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Discovery progress and event ordering | Service changes and acknowledgements | Queue indices and revision tracking |

All 25 tests passed natively and under Miri with four property cases.
They cover property checks, message-order faults, cancellation,
root loss, a boot change before sending a pending receipt and surprise removal at eight lookup and 17 restart packet
accesses. Separate QRTR tests exercise the GLINK, SMEM and IPCC
drivers and audit synchronization and removal at 70 locator and 71
listener register accesses. Six Kani harnesses check queue indices,
receipt separation, page progress, revision consistency, name lengths
and retained entries.

With a packet queue and `NopHal` on x86-64 the future sizes in bytes
are 376 for lookup, 320 for locator execution, 240 for locator
completion, 344 for notifier execution, 304 for notifier completion
and 296 for draining. The
[WASI example](model/examples/qcom_pdr_wasm_demo.rs) runs discovery,
subscription and restart. Criterion targets are compile-checked.
Timing and physical firmware behavior remain unmeasured.
