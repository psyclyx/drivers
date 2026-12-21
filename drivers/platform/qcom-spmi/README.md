# pure-qcom-spmi

## Scope and Linux files

Qualcomm SPMI PMIC arbiter, v5 register layout. Follows
[`drivers/spmi/spmi-pmic-arb.c`](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/spmi/spmi-pmic-arb.c)
for discovery, duplicate PPIDs, extended-long commands, APID ownership,
the arbiter PIC and PMIC-side QPNP interrupts. Holi's 512 APIDs use
separate observer and writer strides.

## Integration

Give `Controller::new` five named `Windows`. `start` caches firmware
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
Fifteen tests and five Kani harnesses. The probe audits and removal sweep
span 61 accesses over a reduced APID table. [Chained interrupts](tests/pic.rs)
cover APID 511, a full 32-bit summary, shared latches, stale events and
cancellation or denial at each enable and disable command.
Debug x86-64 futures over zero MMIO are 552 bytes for read, 688 for IRQ
enable and 448 for recovery, all Send. Criterion builds offset and command
benchmarks. The model demo is `qcom_spmi_wasm_demo`.

## Known gaps

No pre-v5 or v7 layouts, non-data commands, dynamic ownership handoff or
multi-master arbitration. The interrupt worker and parent mask are the
caller's. No physical PMIC tests.

The model advances SPMI targets with the simulator clock. Use
`Qpnp::wired` for a target that drives its own interrupt levels, or
`Qpnp::new` for manually injected inputs. The [RTC wakeup test](../qpnp/tests/clock.rs)
exercises one-shot delivery, the peripheral latch and the arbiter
acknowledgement across a seconds counter wrap.
