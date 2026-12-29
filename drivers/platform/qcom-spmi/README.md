# halos-qcom-spmi

## Scope and Linux files

Qualcomm SPMI PMIC arbiter, v5, v7 and v8 register layouts. v5 follows
[`drivers/spmi/spmi-pmic-arb.c`](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/spmi/spmi-pmic-arb.c)
for discovery, duplicate PPIDs, extended-long commands, APID ownership,
the arbiter PIC and PMIC-side QPNP interrupts. Holi's 512 APIDs use
separate observer and writer strides.

v7 and v8 follow the same file of the
[SM8850 kernel](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f/drivers/spmi/spmi-pmic-arb.c).
They are the same block with other strides and tables, so each is a
`wire::Layout` row (`pmic_arb_v7`, `pmic_arb_v8`). The buses of one arbiter
split one channel numbering. Each bus has its own `Controller`, interrupt
and lock and shares only read-only windows with the other. v8 keeps the
channel map in `chnl_map` and the write owners in `chnl_owner`
(`Windows::tables`). OnePlus 15 (canoe) has a v8 arbiter with two buses:
`Config::canoe(0)` and `Config::canoe(1)`.

## Integration

Give `Controller::new` the named `Windows`, or use
`Controller::with_capacity` when a bus has other than 512 channels. The
count comes from the arbiter on v7 and v8, and `start` fails with
`Invalid::Capacity` when `N` is smaller. `write_window` gives the
register range of a write channel for hardware that takes an address
(`spmi_pmic_arb_map_address`). `start` caches firmware
routing. SPMI clients share the adapter by exclusive borrow. A timeout or
cancellation leaves the command outstanding. `recover` drains that same
channel without resubmission. A terminal denied, failed or dropped result
leaves the adapter available. Enable only lines owned by the local EE.
After enabling all sources, obtain `pic::<N>()` with space for N active
peripheral pages. `Pic::take_irq` reads each group summary once, checks
individual pages when the summary is empty and stages all reads before
acknowledging the PIC. The returned batch owns its events. A single-line
handler can use `irq_handle` instead. The bus worker services the cause
and calls `on_irq` for each event before unmasking the parent.

Mask and synchronize the parent, drain the worker and discard the handles
before changing any registration. Old events are rejected. Configuration
checks the PMIC mask, polarity and enable bits and the PIC access gate.
An interrupted registration stays reserved. Drain the outstanding command
and disable that source before retrying. A cancelled worker clear that
completes successfully in `recover` is never sent twice. After a terminal
clear error, disable and reconfigure the line. Disable every source before
`stop`. The platform supplies the parent route.

## Verification

T1 packing and sense properties, T2 sparse MMIO and SPMI page models,
T3 proofs of offsets, byte count, mapping, polarity and PIC bit selection.
Twenty tests and nine Kani harnesses. The probe audits and removal sweep
span 61 accesses over a reduced APID table. [Chained interrupts](tests/pic.rs)
cover APID 511, a full 32-bit summary, shared latches, stale events and
cancellation or denial at each enable and disable command.
Debug x86-64 futures over zero MMIO are 552 bytes for read, 688 for IRQ
enable and 448 for recovery, all Send. Criterion builds offset and command
benchmarks. The model demo is `qcom_spmi_wasm_demo`.
[Two-bus tests](tests/two_buses.rs) run v7 and v8 with a second bus that
starts inside a summary group, the same page on both buses, interrupt
isolation, topology errors, and an audited removal sweep of the second bus.

## Known gaps

No pre-v5 layouts. A v8 channel of a five-bit SID (eSPMI) is skipped,
because `spmi::Peripheral` has four. The phone has none. No non-data
commands (v2 and later have none in Linux either), dynamic ownership handoff or
multi-master arbitration. The interrupt worker and parent mask are the
caller's. No physical PMIC tests.

The model advances SPMI targets with the simulator clock. Use
`Qpnp::wired` for a target that drives its own interrupt levels, or
`Qpnp::new` for manually injected inputs. The [RTC wakeup test](../qpnp/tests/clock.rs)
exercises one-shot delivery, the peripheral latch and the arbiter
acknowledgement across a seconds counter wrap.
