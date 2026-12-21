# pure-qcom-tlmm

## Scope and Linux files

Holi pin control and GPIO for SM4350. The 156-position mux, wake
and MPM tables and dedicated UFS, SD and eMMC pads come from
[`pinctrl-holi.c`](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/pinctrl/qcom/pinctrl-holi.c).
The neighboring `pinctrl-msm.c` supplies the configuration, IRQ,
extended-GPIO and write-zero-to-clear semantics.

## Integration

Use one controller per TLMM. Check the pin number with `Pin::new`,
save its state and configure the physical level or exact DT mux name.
Eight reserved numbers are rejected. For GPIO IRQs select input then
`interrupt`. The route, sense, mask and forwarding writes are checked
by reading back static configuration fields. A level source can remain
asserted after acknowledgement. On failure keep the parent masked,
retain ownership and retry or restore the pad. Give one `IrqHandle` to the interrupt consumer. Mask the
parent before restoring the pad. Configure storage through `pad` and
`ufs_reset`. Both paths read back the changed fields. `save_pad` and
`restore_pad` cover one storage pad's pull and drive without undoing
other changes to the same register. The UFS reset level stays under
host control.

To retain fields omitted by firmware, supply `Settings` to `apply`.
A bias or drive update keeps the mux, IRQ mask and extended GPIO state.
`Mode::Function` selects only the mux, including `"gpio"` to return to
GPIO with the existing direction and output latch. Use `Mode::Input` or
`Mode::Output` to set the direction explicitly. Call `matches` to check
the selected fields, including an explicit output latch.

The driver verifies the preload before enabling output. On restore
it first masks the interrupt. If the saved pad is an input, it
releases the live output before replacing its latch. Output, mux
and electrical settings are read back before interrupt delivery
resumes. On `Fault::Readback` keep ownership and retry the operation.
Ordinary GPIO `set` remains a posted write. The latch reports the
requested level, which may differ from the physical input.

The local wake gate is separate from pin configuration, an IRQ mask
and the MPM or PDC parent route. On pins with a gate, save
`wake_enabled(pin)` separately before changing it. `wake` issues a
posted write. `wake_checked` also reads back the selected bit,
matching the gate used by
[msm_gpio_mpm_wake_set](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/pinctrl/qcom/pinctrl-msm.c#L1578).
Treat a failed update as uncertain and retain ownership until a retry
or restore succeeds. No wake state is cached. Restore both the saved
pad and the original gate before releasing the pin.

For bidirectional GPIOs configure the mux first. Then call
`gpio::Direction::set_direction` to release the pad or preload the
output latch and drive it, preserving the bias and drive strength.

Read a [SIM presence input](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/misc/sim_detect.c)
with `gpio::Line::read`. For a [cable contact](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/misc/op_ant_detect.c)
sample the line on both edges and again at the deadline returned by
`gpio::Key`. A 500 ms interval matches the kernel confirmation delay.
The platform chooses the pin, bias and active level.

Use `IrqHandle::level` to sample a configured input while the main
controller is driving another line. It reads the physical level and
leaves edge and level IRQ status intact. Keep one acknowledger for
each interrupt and retain the bank's power vote while using the handle.

## Verification and gaps

T1 field properties, T2 simulation of pad state, level and edge IRQs,
storage sharing and reset. The two probe audits and removal sweep
cover 79 accesses. A separate worker-level test sweeps 35 accesses
for every combination of polarity and target level. T3 proofs cover
address ranges, field packing and disjoint storage fields. The 20
tests passed natively and under Miri. Four Kani harnesses. The model demo is
`qcom_tlmm_wasm_demo`. Criterion builds GPIO sample and mux lookup.
All operations are synchronous.

The caller supplies clocks, pin ownership and parent MPM, PDC and GIC
routing. No hardware debounce, open drain emulation or T4 phone test.
