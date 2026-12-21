# arm-pmu

AArch64 PMUv3 per-CPU and DynamIQ DSU cluster event counting, sampling
on the CPU bank and read-only AMU group zero. Implements `perf::Counters`.
A host supplies MRS, MSR, ISB, the target CPU and the IRQ. Register numbers
are the 16 bits between the instruction opcode and register operand.

## Linux references

* [arm_pmuv3.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/perf/arm_pmuv3.c) and
  [arm_pmuv3.h](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/include/linux/perf/arm_pmuv3.h) for allocation, chaining, filters,
  short counts on long counters and sampling.
* [arm_dsu_pmu.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/perf/arm_dsu_pmu.c) for the shared bank, indirect access
  and destructive width probe at handoff.
* [Downstream CPU driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/kernel/perf_event.c),
  [Google monitor](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/arm-memlat-mon.c) and
  [Qualcomm monitor](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/arm-memlat-mon.c) for pinned events.
* [Arm PMEVTYPER](https://support.arm.com/documentation/111107/2025-12/External-Registers/PMEVTYPER-n--EL0--Performance-Monitors-Event-Type-Registers) describes threshold and execution-level filtering.

## Verification

[T1 properties](tests/fields.rs) cover event placement and discovery.
[T2 model tests](tests/) cover overflow delivery and counter reload.
[T3 Kani proofs](src/proofs.rs) cover event selectors and disjoint mappings.

| Component | Coverage |
| --- | --- |
| Register encoding, event bitmaps, layout, selectors and rollover | Independent properties and Kani. The CPU and AMU encodings were also checked against 85 AArch64 assembler instructions. |
| Handoff, reads, IRQ acknowledgement and reload, pause and resume | Timed CPU and DSU models, bounded removal sweep at each operation of the instrumented system register bridge, fence and sync audit |
| [Partitioned PPI](tests/ppi.rs) | Two CPU models overflow on one INTID. The GIC routes each to the local PMU while the other CPU can remain masked. |
| Pair rollover, traps, power loss and topology mismatch | Model injection and recovery tests |
| Host adapter | `arm_pmu_wasm_demo` samples instructions on the model. No control futures. All operations are synchronous. |

Criterion covers allocation and deltas. No timing measurements.
No hardware validation. The host must grant the selected system registers,
restrict scheduling to affiliated CPUs, drain IRQ work before hotplug and
avoid missing a whole counter wrap. AMU visibility and implementation-defined
event availability are firmware and CPU dependent. The driver does not
virtualize events, expose registers to userspace, record SPE traces or manage
sampling buffers.
