# halos-qcom-eusb2-repeater

## Scope

The eUSB2 repeater of Qualcomm PMICs, compatible `qcom,pmic-eusb2-repeater`.
On the OnePlus 15 it is in PMIH010x on the second SPMI bus. The source is
`drivers/usb/repeater/repeater-qti-pmic-eusb2.c` of the SM8850 vendor kernel.

[`halos-eusb-repeater`](../eusb-repeater) drives a separate chip over I²C with
different registers and supply rules, so this is a crate of its own.

## Integration

1. Decode `qcom,param-override-seq` and `qcom,host-param-override-seq` with
   `Tune::from_cells`. Values outside a field are rejected.
2. Turn on 1.8 V, then 3.075 V to 3.3 V. Linux requests 32 mA and 3.5 mA.
3. Call `start` with the role, then bring up the PHY. Call `start` again
   when the role changes: the block has no reset, and a host leaves its
   19.2 MHz clock forced on.
4. Stop the PHY, call `stop`, turn off the supplies in the opposite order.

`Started::ready` is false when the repeater did not report OK within
100 µs. Linux logs that and continues. After an error or a dropped call,
call `start` or `stop` again.

## Verification

Six tests and two Kani harnesses, all model-only: nothing ran on the
phone. They cover both roles of the phone's device tree, writes that do not
latch, bus errors, a drop after each transfer of a start and
removal at each of 132 accesses through the v8 arbiter, with the fence and
sync audits. Futures over the arbiter measure 912 bytes for start and 752
for stop. `qcom_eusb2_repeater_wasm_demo` switches roles.

## Known gaps

No supply control, no debugfs tuning and no `/proc` tuning override. The
electrical effect of the tuning needs a measurement on the device.
