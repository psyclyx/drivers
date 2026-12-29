# halos-qcom-cooling

Thermal requests to the Qualcomm RPM and PMIC level regulators, plus
the per-CPU isolation state machine. Based on
[rpm_smd_cooling_device.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/rpm_smd_cooling_device.c),
[regulator_cdev.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/regulator_cdev.c) and
[cpu_isolate.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/cpu_isolate.c).

## Integration

`Temperature` starts in the cold band. Zero selects the normal band
while retaining the logical zero state. A request above seven saturates
at the critical hot band. Use one active-context RPM service.

`Rail` takes the caller's ordered performance levels. Lend it a dedicated
`regulator::Standby` slot with the correct voltage or floor-level key.
State zero clears this client's enable and retains the first level.
Stopping withdraws both. For both targets, an interrupted update may
already have taken effect. Recover the bus, then the regulator provider
if used, and replay the last acknowledged request with `restore`.

Use one `isolation::Cpu` per cooling CPU. The caller owns scheduler
callbacks, suspend and hotplug serialization, and maximum-state
notifications. Call `allow_online` before ordinary CPU bring-up.
`reconcile` requests a retry for a blocked CPU after the restriction
lifts. It retains the reference state when a scheduler operation fails.

## Verification

T1 covers band and table selection, CPU hotplug, failed transitions
and suspension. T2 uses firmware and regulator models for lost replies,
cancellation, independent enable and level votes, a WASI demo, and an
RPM integration test with 305 GLINK and IPCC removal positions.
T3 checks band clamping, state bounds and hotplug admission. The
x86-64 debug futures with test targets take 256 bytes for temperature
start, restore and stop, 264 for a band change, 248 for a rail change
and 240 for rail stop. Criterion builds without running. Hardware
thermal response and scheduler behavior remain unverified.
