# halos-psci

AArch64 Power State Coordination Interface, standard function IDs from
0.2 through 1.2 over an injected SMC or HVC conduit. The controller owns
discovery and suspend coordination. It has no CPU list or platform state
table. It uses the same `arm-mpidr` affinity fields as GIC routing.

Sources include [Arm DEN0022E](https://documentation-service.arm.com/static/640f584656ea36189d4e94a4),
[Linux PSCI](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/psci/psci.c),
[arm64 CPU operations](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/kernel/psci.c)
and [the public IDs and masks](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/uapi/linux/psci.h).

* `start` detects the revision, CPU_SUSPEND argument format, optional
  native operations, OS coordination and SMCCC version. The default
  coordination mode is platform-controlled. Supply a different initial
  mode when the loader already requested it.
* `cpu_on` and `wait_for` separate submission from affinity polling.
  Use a separate handshake with the secondary CPU to confirm kernel entry.
  Check migration requirements with `residency` before taking a CPU down.
* `smccc::psci::Suspend` allows low-power controllers to borrow the
  service. A lost mode-change acknowledgement blocks CPU_SUSPEND until
  the mode is recovered. `stop` restores the initial mode.
* `count` and `residency_us` require feature discovery and preserve all
  64 bits. The firmware can assign statistics IDs separately from idle IDs.
* CPU_OFF, CPU_FREEZE, SYSTEM_OFF, SYSTEM_RESET, SYSTEM_RESET2 and
  SYSTEM_SUSPEND cannot succeed by returning to the caller. The model
  records accepted requests, then returns to test handling an unexpected
  return. Reset type and cold-boot memory protection are explicit.

## Verification

[T1 properties](tests/prop.rs) cover function and reset encoding.
[T2 model tests](tests/) cover SMCCC calls and error handling.
[T3 Kani proofs](src/proofs.rs) cover operation selection and argument frames.

| Component | Verification |
| --- | --- |
| 21 native IDs, argument widths, reset types, signed returns | Kani and independent property tests |
| CPU affinity, resume entry, idle encodings | Kani and properties in arm-mpidr and smccc |
| Discovery, 0.2 compatibility, hotplug, migration, suspend, statistics and memory coverage | service model, injected errors, lost acknowledgement and stalled startup |
| Startup to shutdown | WASI demo, fence and sync audit and surprise removal at 58 simulator conduit accesses |

The Send affinity wait future is 296 bytes with NopHal and the scripted
monitor on x86-64. Other operations are synchronous. The benchmark builds
without a privileged instruction. No timing measurements.

The host must provide actual exception-level entry, context save and
resume, coherent mappings, quiescence of other CPUs and wake sources.
The model cannot validate those steps on silicon. No legacy 0.1
platform-numbered calls or AArch32 entry protocol.
