# halos-qcom-mpm

96-source MPM request RAM and RPM notification, following
[qcom-mpm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/irqchip/qcom-mpm.c),
[the Holi parent routes](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/irqchip/qcom-mpm-holi.c) and
[system_pm_rpm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/system_pm_rpm.c).

Give the controller exclusive access to the AP request RAM and map the
IPC register separately. Use `Pin::new` with an MPM input supplied by
the pin controller or the firmware IRQ specifier. `Pin::intid` includes
the GIC private interrupt range. The two EUD inputs share a parent.

The kernel flushes RPM votes before the sleep handoff. Preparation
sets the absolute architectural compare value, then clears stale
status. The final IPC write is synchronous. Re-pend only the edges
reported by `Wake::replay`. Level lines remain the responsibility
of the parent. The doorbell is write-only and has no local completion.

The worker rechecks the sticky RAM status. A queued snapshot with
sources missing from this request returns `Invalid::Stale` and leaves
the current request active. Additional latched edges are replayed too.
Drain the parent interrupt before another handoff. Empty timer events
and repeated identical sets of edges have no hardware sequence number.

T1 checks replay against individual status bits. T2 covers the GIC
distributor, TLMM, timer expiry, missing readback, stale events, the
MMIO audit, removal and WASI. T3 proves pin bounds and grouping.
On x86-64 debug, configure and enable are 880 bytes, prepare 584
and stop 736. The replay benchmark is compile-only. Platform power
collapse and RPM firmware run outside the model.

The `rpm::sleep::Wake` implementation permits a cancelled preparation
to be retried or withdrawn before posting. Interrupted pin changes
still require full restoration. The next write drains any posted word
and finishes the remaining readback delay, including after cancellation
and on stop. The next preparation replaces both unpublished timer halves.
