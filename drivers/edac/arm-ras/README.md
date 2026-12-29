# halos-arm-ras

Arm RAS CPU and shared-cache error reporting. See the LineageOS
[Kryo EDAC handler](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/edac/kryo_arm64_edac.c),
[Exynos interrupt driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-ecc-handler.c),
[bank decoder](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-utils.c) and
[register layouts](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/system-regs.h).

## Integration

Check firmware access and CPU RAS support before binding an
`arm_sysreg::ErrorSync` port. Pin each controller and its IRQ handler
to the same CPU. Supply a MIDR to `Config::kryo` or `Config::exynos`.
Assign shared Kryo reporting to one CPU. On Exynos, feed the host's
interrupt numbers and CPU masks into `Routes`. Use `changes` on CPU
hotplug and `check` on delivery. Translate the selected logical CPU
into a distributor affinity before routing the interrupt.

Start with interrupts masked. Reserve `capacity()` output slots and
drain `Source::All` before enabling delivery. The same sequence applies
after resume. Kryo preloads its counters only for idle records because
the register also contains the error location, as described in the
[Cortex-A55 TRM, section 3.3.5](https://documentation-service.arm.com/static/649ac6d4df6cd61d528c2bf1#page=391).
If `pending()` is true, call `rearm` after servicing outstanding reports.
Serialize this with the IRQ path. The host must exclude concurrent
writers and quiesce new errors during counter initialization.

Consume populated slots even after a failed acknowledgement. Keep the
line masked while handling retained records, including shared Kryo bus
errors. Exynos synchronizes errors with ESB, observes firmware-owned
controls and clears nonzero primary syndromes after capture. The host
decides how to escalate. Quiesce all handlers before `stop`, which
restores the saved Kryo controls.

## Verification

T1 checks seven register encodings against the AArch64 assembler, MIDR
selection, syndromes and CPU targeting. T2 exercises both bank layouts,
power loss, pending faults, trapped accesses, hotplug through the GICv3
model and surprise removal at 264 proxy accesses. T3 covers private and
shared layout decoding, Exynos acknowledgement and CPU affinity. The
WASI example reports a private data cache error. Criterion measures
decoding. No physical testing.
