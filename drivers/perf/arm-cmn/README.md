# halos-arm-cmn

## Scope

Arm CI-700 PMU. Implements discovery, counter allocation and counting
from [drivers/perf/arm-cmn.c](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/perf/arm-cmn.c) in the
[Android common kernel revision](https://github.com/LineageOS/android_kernel_google_gs-6.1_manifest/blob/136dceb3137503e6169acdca8625f2910a68a826/default.xml) used by LineageOS.
[Module selection](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/zumapro/vendor_ramdisk.modules.zumapro) and
[perf event syntax](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/Documentation/admin-guide/perf/arm-cmn.rst) are reference material. No firmware
binding, address, interrupt number or machine identification is embedded.

| Layer | Responsibility | Verification |
| --- | --- | --- |
| `arm-ci`, `mesh` | Node identity shared with Booker, two-level child walk, ports, combined nodes, local monitors, sorted global domains | T1, T2, T3 |
| `wire`, `allocation` | Linux raw events, filtered node and flit counts, DTM pairing, independent DTC assignments, transactional groups | T1, T2, T3 |
| `ctrl`, `irq` | Master freeze, global reload, overflow service, final counts and teardown | T2 with T3 rollover proofs |

## Integration

Give `Controller<M, N, D, E>` a powered aperture, its byte length and
configuration frame offset. N counts internal nodes including XPs and
DTCs, D counts DTMs, E counts simultaneous events. The controller owns
the PMU exclusively and leaves RAS registers untouched. It rejects an
already enabled PMU. Supply ordered MMIO with native aligned 64-bit
accesses. Register the shared or per-domain IRQ handler while masked.

Use `Event::parse` for perf config, config1 and config2. For example,
`Event::all(Kind::Hnf, 1)` counts cache misses. An optional routing
ID selects one node. A class-wide event needs one local lane per
matched source and one global counter per involved domain. Each DTM
has four local lanes. Each DTC has eight global counters and a cycle
counter. Unavailable hardware or incompatible shared fields reject a
whole group before the first write. The compact `perf::Counters`
adapter also accepts an eight-bit node class in the top byte and an
eight-bit event below it. Use `reserve_group` and `snapshot` for a
common start and a common observation time.

Handle overflow notifications promptly. A 32-bit global counter counts
carries from the 16-bit locals. The cycle counter is 40 bits. The
driver primes both at half range. Missing a complete period cannot be
detected. Pause retains hardware state. Stop before power loss and
drop old IDs, handlers and queued notifications. After removal or a
control readback failure, quiesce the device and start a new session.

## Verification

22 native tests and seven Kani harnesses. T2 drives virtual time and
programmed input muxes, including the six-port and four-domain cases,
partial allocation unwind, watchpoint pairs, stale handles, all-ones
payloads, burst rollover, shared IRQs and retained counters. The audit
checks fences, sync and surprise removal at 109 MMIO accesses. A local
differential compiled the Android kernel event macros and
`arm_cmn_wp_config`. All 1,077,248 class, event and filter tuples
through class 0x106 matched, including 437 named combinations fitting
CI-700's selector width. All 6,144 valid comparator encodings matched.

No waits or control futures. Criterion builds selector decoding and
routing benchmarks. The WASI demo samples cycles and cache misses on a
two-domain mesh.

## Known gaps

CI-700 only. No trace capture, sampled instruction pointers, userspace
perf ABI, PMU multiplexing, CPU affinity policy or other CMN variants.
The model supplies already matched watchpoint hits. It does not
simulate flit contents or event propagation latency. No T4 hardware
measurements.
