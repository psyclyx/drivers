# halos-qcom-gclk

The cycle counter of each CPU cluster of the SM8850, node `qcom,cycle-cntr`
(`qcom,gclk`). The scheduler takes the speed at which a task ran from it.
The only source is
`kernel/sched/walt/walt_gclk_cycle_counter_driver.c` of
`android_kernel_oneplus_sm8850` (b41ca28f), with its use in `walt.c`.

| Cluster | Register |
| --- | --- |
| 0 | `0x19880400` |
| 1 | `0x1a880400` |

This is a new crate. `qcom-epss` also counts cycles, with 32-bit counters
for each core inside a clock controller that this phone does not have. Here
there is one 64-bit register for a cluster and nothing to set.

## Integration

Map eight bytes for each cluster and make a `Counter`. Keep a `Sample` for
each task, and take cycles or a mean clock from two of them. A counter has
no state, so any context may read it. `Mmio::read64` must be a single
access, as `readq_relaxed` is in Linux. The default of the trait reads two
halves, which can belong to different counts.

## Differences from Linux

- Linux adds the difference of each reading to a total under a lock. As
  the register has 64 bits, the total is the register, and there is no lock.
- If the register falls, Linux takes it for a wrap and gets a difference
  close to 2^64. Here such a pair has no number.

## Layout

`src/lib.rs` is the driver, `model/` a cluster that counts virtual time.

## Verification

Model-only. No SM8850 has run this driver.

| T1 | T2 | T3 |
| --- | --- | --- |
| Property: any pair of readings has the exact quotient or none | Three tests: changing clock, idle, restart, `Send`, loss at each of 4 accesses with the ordering audit | One Kani proof of the difference |

There are no futures. A WASI demo is in `model/examples` and a benchmark in
`benches`.

## Known gaps

The source does not say:

- which clock is counted. The scheduler uses it as the clock of the CPUs of
  the cluster.
- if the counter stops while a CPU or the cluster sleeps, or restarts after
  a loss of power. A comment in `walt.c` calls the first probable.
- if the register can be read while its cluster is off. Read it from a CPU
  of the same cluster.
