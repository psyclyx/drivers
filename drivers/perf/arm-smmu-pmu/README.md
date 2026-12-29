# halos-arm-smmu-pmu

Performance counters of an Arm SMMUv2 and the cache and page walk statistics
in Qualcomm's version of it. The reference is `drivers/perf/arm_smmu_pmu.c` in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).
The SM8850 has two such nodes, `apps_smmu_pmu` and `gfx_smmu_pmu`.
[smmu-v2](../../iommu/smmu-v2/) drives the SMMUs themselves.

`Controller` runs the programmable counters. They come in groups, one per
translation buffer unit, and each group can be limited to one stream match.
`Statistics` runs the twenty fixed counts of the translation control unit.

## Integration

1. Map both windows of the node. Keep the SMMU powered while the counters run,
   for `gfx_smmu_pmu` by keeping the GPU on.
2. `start`, then `open` an event on a group and `read` it.
3. Neither node has an interrupt. Call `poll` and `Statistics::sample` from a
   timer before a 32-bit count can wrap. On a board with interrupts pass
   `irq` and call `service` from the handler.
4. The switch of the statistics can be written by the secure monitor only.
   Provide its [halos-scm](../../../subsys/scm/) port and the physical address of the first window.
5. Call `pause` before the SMMU loses power and `resume` afterwards. If the
   power went away without warning call `lost` first.

## Differences from Linux

- For a filtered event Linux overwrites the group control with the filter bit
  alone, which clears the enable bit it wrote just before. This driver writes both.
- Linux stops the whole group when one of its events stops, and lets a second
  event change the filter of the first. Here the group runs until its last event
  closes, and events with different filters cannot share a group.
- Linux treats each statistic as an event that flips the common switch. Here all
  twenty start and stop together.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Totals match a plain sum for any sequence of counts on all groups |
| T2 | Thirteen tests in all, with a model of the SMMU counters and the monitor: layouts, groups and filters, wraps at 32, 48 and 64 bits, overflow interrupt, power loss, refused, lost and dropped monitor calls, loss of the device at each of 53 and 40 accesses, fence audit |
| T3 | Three Kani harnesses: every counter of a group exists, differences are exact across a wrap, statistics lie in the window |

Send futures take 256 bytes to start the statistics and 256 to stop them.
The WASI demo counts accesses and TLB hits. Benchmarks compile only. Nothing ran on
hardware.

## Known gaps

Linux does not explain the values it writes to the switch of the
statistics. Whether the secure monitor accepts them for the SMMU of the GPU is
not known. More than 32 counters are refused, since the set and clear registers
in use have one word. Events that happen between reading and reloading a counter
in `service` are lost, as in Linux.
