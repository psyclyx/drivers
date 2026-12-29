# halos-gic-its

The interrupt translation service of an Arm GICv3, which turns the messages
of devices into locality-specific interrupts (LPIs), and the LPI part of the
redistributors. `halos-gic` has the rest of the GIC and acknowledges LPIs like
any other interrupt.

This is a new crate, as `halos-gic` uses no memory, and this block is a command
queue with tables in memory.

On the Qualcomm SM8850 the ITS is at 0x17040000. The PCIe root port sends its
messages there as devices 0x1400 and 0x1401.

## Sources

| Part | File |
| --- | --- |
| All sequences | mainline `drivers/irqchip/irq-gic-v3-its.c` |
| Registers | mainline `include/linux/irqchip/arm-gic-v3.h` |
| Addresses, device numbers | `infiniti-24831.dts`: `msi-controller@17040000`, `msi-map` |

## Layout

| File | Contents |
| --- | --- |
| `src/wire/` | commands, shape of a table |
| `src/ctrl.rs` | queue, tables, devices, events, suspend |
| `src/lpi.rs` | property and pending tables |
| `model/` | an ITS that keeps its state in those tables |

The caller allocates everything: `probe` says how much, `place` when a device
needs another page. A `Device` keeps its translation table until the ITS has
let go of it, also when a future is dropped.

## Verification

Model-only. No device has run this driver.

| T1 | T2 | T3 |
| --- | --- | --- |
| 1 property: events arrive where they were sent after any calls | 16 [model tests](tests/) with the fence and cache audits and the hardware gone at each of 99 accesses | 3 [Kani proofs](src/proofs.rs): commands, table sizes, queue space |

Futures: 376 to 512 bytes. A WASI demo is in `model/examples` and a benchmark in
`benches`.

## Differences from Linux

- Each command waits for the one before. Linux only holds a lock while it
  adds them.
- A second refusal of a table's shareability is an error. Linux would try
  forever.
- The wait for `GICR_SYNCR` has a bound of 1 s.
- `resume` maps every collection that the ITS kept inside. Linux does that
  for the CPU that resumes, as the others are off.

## Known gaps

- Nothing for guests (GICv4): the table of virtual CPUs stays off.
- LPI tables that a hypervisor or an earlier kernel reserved
  (`RDIST_FLAGS_RD_TABLES_PREALLOCATED`) are not taken over.
- Buffers have to be below 2^48.
- Parts with a workaround in Linux's `its_quirks[]` are refused, except for
  those that only need `Config::coherent` off.
- If the ITS stops on a bad command, all later ones time out. It does not say
  why.
- The caller hands out LPI numbers.
