# halos-qcom-scm

## Scope

Qualcomm Secure Channel Manager over SMCCC32 or SMCCC64. Implements
[convention discovery, register framing and retry](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm-smc.c).
Service requests and the
[VM assignment transaction](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm.c)
live in `subsys/scm`. The kernel owns the exception conduit defined
by `subsys/smccc`.

## Integration

Use an aligned secure-visible 56-byte argument area for requests with
five to ten arguments. Smaller requests use registers alone. Supply a
finite immediate resumption budget to `Config::probe`. The firmware
interrupt loop in Linux has no finite cap. Keep the controller on the
same exception context during a continuation, preserve a6 and retain
all referenced storage. `resume` returns the final service result.
A new call is rejected while a continuation remains outstanding.

Only standard calls retry EBUSY. The default waits at least 30 ms
between attempts for up to 630 ms. A transport error and a service
result are distinct. Call `Reply::check` only for statuses where a1
equal to zero denotes success.

## Verification

| [T1 properties](tests/control.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Calling conventions | Secure monitor retry and completion | Indirect argument addressing |

Fifteen native tests cover discovery and fixed-width register frames,
all argument counts, shared storage assignment, continuation and
cancellation, firmware errors and transport loss. Three Kani harnesses
cover continuation registers, indirect bounds and return status.
The model exposes each exception through a simulation-only register
pair so the DMA ordering audits and ten-boundary removal sweep cover
real firmware argument publication. `qcom_scm_model::fixture` lets a
service client run the same audits with an independent firmware
responder. An eight-access sweep checks that interrupt continuations
and busy retries dispatch one completed request with all ten arguments.
Eight GIC class calls, one for each CPU of the SM8850, pass a removal
sweep of 18 accesses. QTEE clients distinguish explicit EBUSY rejection from uncertain
transport completion, with a separate retry interval and deadline. The debug x86-64 call future
is 416 bytes. WASI exercises interrupted and busy calls. Criterion
covers register packing and resumption.

## Known gaps

Compared for SM8850 with [qcom_scm-smc.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/firmware/qcom/qcom_scm-smc.c).
Status 2 and 3 (sleep on and wake a wait queue) belong to `qcom,scm-v1.1`
firmware, which takes several calls at once. The SM8850 phone has plain
`qcom,scm`, so they are not handled and would surface as
`Fault::Firmware`.

The model consumes extended arguments and validates reentry. It cannot
verify target firmware behavior or the kernel's exception entry.
Legacy pre-SMCCC firmware and virtualized HAB conduits are outside this
driver. Host-specific clock and shared memory setup remain external.
