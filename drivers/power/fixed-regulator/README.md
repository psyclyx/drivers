# halos-fixed-regulator

Fixed-voltage supplies and switch-only resources. The owner passes the
voltage, polarity, boot and always-on policy, switch timing, pin and
transport. Source behavior follows
[fixed.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/fixed.c)
and the enable/disable paths in
[core.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/core.c).

Use one controller per physical gate. Configure the pin before calling
`start`, take a binary `port` for consumers, and use `regulator::Manager`
to arbitrate multiple votes. A zero level withdraws the vote. It leaves
wired and always-on supplies powered. Restore the boot state with
`stop` after releasing all users.

The controller saves readiness and re-enable deadlines across cancellation.
After ambiguous bus failures recover the bus first, then repeat the
transition. With shared votes, call `Manager::recover` to reapply the
last committed demand. A potentially lost disable acknowledgement forces
the entire off-on interval before enabling again.

## Verification

[T1 properties](tests/prop.rs) cover supply votes.
[T2 model tests](tests/) cover enable polarity and settling delays.
[T3 Kani proofs](src/proofs.rs) cover target voltage and range.

| Component | Verification |
| --- | --- |
| Voltage range and permanent power | Kani, unit |
| Vote aggregation, polarity, physical timing | proptest against timed pin model, WASI demo |
| Mid-transaction and startup cancellation, lost acknowledge, removal | simulation, bus injection |
| Bus-backed gates | QPNP GPIO over SPMI |
| Local gates | Exynos pin controller, fence/sync audit and removal across 25 MMIO operations |

Send futures with NopHal and the timed pin model on x86-64 measure 360
bytes for start, 352 for set_enabled and 408 for stop. The benchmark
builds with the other targets. No timing measurements.

The parent supply, pinmux, optional power-good input, settling margins
and dependency order are external. The controller reports a commanded
level after the specified delay and cannot measure rail voltage. No
physical regulator testing.
