# halos-qcom-rpmh-stats

## Scope

`ram@c3f0000` (`qcom,rpmh-stats-v4`) and `sys-pm-vx@c320000`
(`qcom,sys-pm-violators`, `qcom,sys-pm-canoe`) of SM8850, after `drivers/soc/qcom/qcom_stats.c` and
`sys_pm_vx.c` of `android_kernel_oneplus_sm8850` (b41ca28f). A crate of its
own: `qcom-sleep-stats` reads the records of single processors in shared
memory, this one the message RAM of the always-on processor, which answers
to messages. The records of the processors of SM8850 have the format that
`qcom-sleep-stats` knows.

`sys_pm_vx_v2.c` of the same kernel matches `qcom,sys-pm-violators-v2` only,
which the phone does not have, so its log format is left out.

## Layout

- `stats`: three sleep records of the system, time in each DDR mode,
  bandwidth and CX votes of all clients, latest DDR changes.
- `violators`: the log of clients that kept the system from sleeping.

Times are ticks. `rpmh_stats::Record` turns them into residency.

Where it differs from Linux:

- A sleep record counts once two reads agree.
- A violator log ends with its window, whatever its header says.
- Linux gives up on all DDR times if a frequency has no entries. Here each
  mode comes with its count.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Offsets for any firmware value, votes | T3 | two Kani proofs |
| DDR modes | T1 | property test |
| Records, votes, log, errors | T2 | eight model tests |
| Ordering, removal | T2 | audit and removal at every access |

Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- The records of the islands in shared memory (items 653 and 661) are left
  out: they belong to a reader of shared memory.
- When to watch for violators after a failed sleep is policy of the kernel.
  Linux keeps it off unless a debug switch is set.
- The message that crashes the phone on purpose is left out.
- The units of the bandwidth votes and the meaning of the history words are
  not in the sources.
