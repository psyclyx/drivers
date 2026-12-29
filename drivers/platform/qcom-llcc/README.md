# halos-qcom-llcc

The last level cache of the SM8850 (Canoe, mainline name Kaanapali), LLCC
version 6. A slice is a part of the cache for one use, such as the display
or the GPU.

- `Controller` programs the slice table, switches slices on and off for
  their holders and sets how lines get stale.
- `Edac` reads and clears the bit errors of the tag and data RAMs.
- `Pmu` counts cache reads for each CPU, for memory latency scaling.

The methods of the last two are synchronous. This is a new crate, as no
existing driver has this register layout.

## Sources

| Part | File |
| --- | --- |
| Slices, all three tables | `drivers/soc/qcom/llcc-qcom.c`, `include/linux/soc/qcom/llcc-qcom.h` |
| Bit errors | `drivers/edac/qcom_edac.c` |
| Read counters, version 3 | vendor `drivers/soc/qcom/dcvs/qcom_llcc_pmu.c` |

Mainline 7.4-rc2 and the OnePlus kernel for the SM8850 (6.12). The table
rows are hardware facts from the vendor file.

## Layout

| File | Contents |
| --- | --- |
| `src/ctrl.rs` | table, activation, staling |
| `src/slice.rs` | a slice and its register values |
| `src/table.rs` | the rows of the chip, chosen by its fuses |
| `src/edac.rs`, `src/pmu.rs` | bit errors, read counters |
| `src/regs.rs` | registers |

## Verification

Model-only. No SM8850 has run this driver.

| T1 | T2 | T3 |
| --- | --- | --- |
| 1 property: misfit slices are named | 12 [model tests](tests/) with removal at each of 1219 accesses | 5 [Kani proofs](src/proofs.rs): attribute, capacity and bit packing, error counts, counter scale |

Futures: `start` 552 bytes, `activate` 480 bytes. A WASI demo is in
`model/examples` and a benchmark in `benches`.

## Differences from Linux

- A slice command is polled each microsecond. Linux reads without a pause.
  `start` refuses a zero pause, because such a wait does not end where only
  sleeps move the clock.
- `Edac` reads all banks before it clears them, as one clear covers all,
  and reports single and double errors of the same bank together.
- Each slice changes its own bit in `TRP_SID_DIS_CAP_ALLOC`. The vendor
  driver writes the word and drops the bits of other slices.

## Known gaps

- Vendor and mainline differ in four rows (`MDMPNG`, `CPU_MTE`, `ISLAND1`,
  `MDM_PNG_FIXED`). The vendor values are used.
- The slice heuristics run in the CPU control processor, behind SCMI.
- `slc_perfmon` is a profiler and is left out.
- Tightly coupled memory and tables set by firmware are not supported.
