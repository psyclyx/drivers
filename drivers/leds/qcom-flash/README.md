# pure-qcom-flash

PM6150L MVFLASH v2 controller for up to three LEDs.
[LineageOS leds-qpnp-flash-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/leds/leds-qpnp-flash-v2.c)
supplies the converter settings, resolution workaround, hardware trigger
constraints, timers and power equations.
[Linux leds-qcom-flash.c](https://github.com/torvalds/linux/blob/master/drivers/leds/flash/leds-qcom-flash.c)
supplies the three-channel status layout and thermal alarm priority.

Pass populated channels with LED ratings, limits, trigger source and
maximum pulse duration. Supply an input budget or a simultaneous battery
sample with the non-flash load. Conversion rounds down. A request above
the safe total returns the current ceiling in µA. Sample the battery
again after a significant load change. The caller votes for the external
regulator and keeps the trigger pins inactive during reconfiguration.
On loss of the bus remove the upstream supply. The driver does not
provide a software substitute for the PMIC safety timer.

For gauge-backed pulses `qcom_flash::Battery` is the shared
`charger::Battery` type. Use `qcom_qg::Controller::flash_supply` for
QG systems after validating the pack, or supply equivalent measurements
from another gauge. Positive current denotes discharge.

The combined enable write allows paired flashes. Each sink has its own
current and pulse duration. An unchanged channel retains its timer while
another one is switched. Process expiration and fault events through
`on_irq`. If a write or thermal probe is interrupted, recover with
`stop` before starting again.

| Component | Verification |
| --- | --- |
| DAC, durations and derating | T1 properties and T3 symbolic checks |
| Voltage sag, thermal limits, external trigger and concurrent pulses | T2 SPMI target and WASI demo |
| Power loss and access ordering | T2 PMIC arbiter trace and removal sweep |

The main x86-64 debug futures over the arbiter are start 1016 bytes,
apply 1128, available 1024, IRQ worker 1032, ramp wait 1168 and stop 848.
The current planning bench is compile-checked. The model uses explicit
temperature and timer stimuli. No hardware measurements, four-channel
layout or PMI632 charger-specific power path.
