# halos-qcom-pdc

## Scope

`interrupt-controller@b220000` (`qcom,canoe-pdc`, `qcom,pdc`) and
`pdc@b370000` (`qcom,canoe-pcie-pdc`) of SM8850, after
`drivers/irqchip/qcom-pdc.c` and `drivers/soc/qcom/pcie-pdc.c` of
`android_kernel_oneplus_sm8850` (b41ca28f), pins from `canoe.dtsi`. A crate
of its own: the MPM of Holi (`qcom-mpm`) is a request in message RAM for
the RPM, this is a block with registers, one for each pin.

## Layout

- `ctrl`: triggers and enables of the pins, and the restore after a sleep
  that lost them.
- `wire`: the pins with their GIC interrupts, and what the GIC has to be
  told. The PDC inverts low and falling signals.
- `pcie`: the wake GPIO of the PCIe block.

Both register layouts are covered, with the enable bits in banks before
version 3.2 and in the pin settings since.

Where it differs from Linux:

- The wait for a restored pin ends after 1 ms. Linux waits forever.
- A pin without a trigger cannot be enabled, as it could not be restored.
- The PCIe side is read back once after a change.
- Restoring keeps the bits of a pin besides trigger and enable as found.
  Linux writes back what it last wrote.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Pin to interrupt, register offsets | T3 | two Kani proofs |
| Sequences of settings and losses | T1 | property test |
| Triggers, phantom, sleep, PCIe | T2 | eight model tests |
| Ordering, removal | T2 | audit and removal at every access |

Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- The variant with the SPI configuration behind secure calls
  (`qcom,scm-spi-cfg`) is left out. This device tree does not use it.
- The workaround for the enable banks of X1E is left out.
- Which GPIO leads to which pin is in the pin controller.
