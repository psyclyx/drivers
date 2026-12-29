# halos-qcom-dcc

Qualcomm DCC v2 peripheral counter sampling. There are two layouts.
Compact silicon has eight slots. Extended silicon reports its list
count and optional transaction watchdog. Both support software, CTI
and platform capture into the host's assigned SRAM.

## Integration

Pass the control window and a mapping starting at the first byte of a
disjoint, reserved SRAM partition. `Config::linux` takes the partition's
offset within DCC SRAM and its byte size. A zero transaction timeout
preserves the hardware timer. Select the trigger in the configuration.

Restrict each `Counters` aperture to approved, side-effect-free registers
on one fabric. Build `Read` entries from their register offsets. Long
reads split into hardware bursts and adjacent ranges can share a link.
`List::new` checks the slot index and computes the exact space required.
`Controller::new` checks all lists, including duplicates, before MMIO.

Serialize acquisition with other DCC users. Reserve source power, clocks
and CTI routing while armed. Use `capture` from a worker. The output
preserves caller list and counter order. `Source::Latched` requires a
confirmed external trigger. Errors invalidate the entire sample. After
failure or cancellation call `stop` to drain the engine, scrub only the
used words and release claimed lists. Keep the mappings and source votes
until stop succeeds. Reconcile a lost lock before allowing another owner
to use that partition.

## Sources

The [LineageOS driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/dcc_v2.c)
provides the hardware identification, list format, trigger sequences
and status bits. See `dcc_config_add`, `__dcc_ll_cfg`, `dcc_enable`,
`dcc_sw_trigger` and `dcc_disable`. For compact silicon use the
[original v2 register layout](https://android.googlesource.com/kernel/msm.git/+/baa450c9bf1c44474c35fd9784b6b3931fb130a2/drivers/soc/qcom/dcc_v2.c)
for status at 0x0c and separate interrupt enable and status words at
0x30 and 0x34. This avoids aliasing those registers when converting
offsets from the extended layout.

## Verification

[T1 properties](tests/controller.rs) cover mixed counter lists.
[T2 model tests](tests/) cover capture control and mapping loss.
[T3 Kani proofs](src/proofs.rs) cover permitted ranges and packet packing.

| Component | Evidence |
| --- | --- |
| Boundaries and encoding | Kani range and link proofs, randomized mixed AHB and APB lists, model interprets the resulting words |
| C comparison | 36,107 descriptor words matched across 8,194 lists. Two externally supplied lists used 201 and 335 descriptor words to capture 363 and 632 values |
| Ownership | Preoccupied lists, missing lock, rejected SRAM and control writes, cancellation, timeout recovery and CTI suspend and resume |
| Removal | Fence and sync audits and sweeps at 118 compact and 123 extended accesses |

Nine native tests and two Kani proofs. The debug x86-64 start, capture
and stop futures measure 392, 440 and 408 bytes over `ZeroMmio`.
The benchmark packs 64 requests. The WASI demo consumes a latched pair.

## Known gaps

Read-only SRAM snapshots. No trace-port streaming, write descriptors,
loops, hardware change-comparison interrupts or kernel crash hooks.
No physical hardware testing.
