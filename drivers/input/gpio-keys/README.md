# halos-gpio-keys

Interrupt-driven physical keys, switches and one-value axis buttons.
Reference behavior follows LineageOS
[gpio_keys.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/keyboard/gpio_keys.c)
and the [upstream driver](https://github.com/torvalds/linux/blob/master/drivers/input/keyboard/gpio_keys.c).

## Integration

Supply one descriptor per button. Use `gpio::input::Local` for a pin
controller on MMIO, a probed `qpnp::Pin` for a PMIC GPIO, or
`gpio::input::Pair` for two banks sharing a bus. The caller configures
pin mux, bias and any hardware filtering. Set the software interval to
zero for a fully debounced input. `Button::key` defaults to 5 ms.

Apply `route` to each parent IRQ after starting, masking a button or
changing the suspend state. Forward already acknowledged transitions
in timestamp order. `on_irq` publishes short wake presses and dedicated
IRQ pulses immediately. At `deadline`, run `service` to read all due GPIOs
or release a pulse. A failed or cancelled scan preserves the entire set
of pending events. Publish each completed batch as one input frame.
Keep the wake reference until `stay_awake` clears. Resume resamples
enabled GPIOs before normal interrupt routing resumes.

For timed key combinations, supply the required down and up codes to
`combo::Combo`. Feed each GPIO key frame and ordered PMIC key transition
through `event` or `key`. Respect the combination's wake reference,
drain `service` while due and dispatch the returned notices in order.
A release can cancel an unserviced hold. Optional work scheduled on a
delivered press survives release until its own deadline or `stop`.
See [keycombo.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/input/keycombo.c)
and [keydebug-core.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/input/keydebug-core.c).

## Magnetic cover sensor MKH100A

The OnePlus 15 detects its magnetic cover with a digital Hall switch.
The part has no registers and no bus: its output is low while the cover
is attached. That is a switch on a pin, so it is a preset of this crate,
`Button::mkh100a(pin, code)`, and not a new one. The behavior comes from
`magcvr_mkh100a.c` and `magnetic_cover_core.c` under
`oplus/kernel/device_info/magnetic_cover` of the vendor modules, the
wiring from the node `oplus,magcvr_mkh100a` of the phone's device tree.

| Item | OnePlus 15 | Owner |
| --- | --- | --- |
| signal | TLMM GPIO 98, input, no bias, 2 mA | `qcom_tlmm`, `Pin::on(Soc::Canoe, 98)` |
| supply | `vcc_1v8`, 1.8 V, 200 mA load | caller, on before the first sample |
| settle | 10 ms after the pin becomes an input | caller, `mkh100a::SETTLE` |
| interrupt | both edges, also in suspend | `route` |
| sample | 50 ms after the edge | `mkh100a::DEBOUNCE` |
| reader of the position | wireless charging | caller |

Three differences from the vendor driver. It reports after every
interrupt, this crate only a changed position. It samples 50 ms after
each edge, this crate 50 ms after the last one, which gives the same
final position. It reports nothing when unloaded, while `stop`
and `enable` with false report a switch as off, so do not take that
event for a removed cover. After `start`, `pressed` gives the position,
also when no event was due. The phone defines no input code for the
cover, so the caller chooses one.

Not covered: the I2C cover sensors AK09973 and MXM1120 of the same vendor
directory, with their thresholds and calibration, and the interrupt storm
timer (`check_hrtimer_params`). The phone's node uses none of them.
Model-only, no test on a phone.

## Verification

T1 checks wake polarity and random switch traces against an independent
quiet-time model. Random combination traces check paired callbacks. T2 covers PMIC GPIO reads, short wake presses, selective
masking, IRQ-only release extension, mixed switch and axis events, failed
and cancelled scans and removal over 54 Exynos pin controller accesses.
A PMIC test combines simultaneous S2MPG14 edges with a debounced GPIO.
The cover sensor runs behind the SM8850 pin controller in 6 tests, with
the cover attached at start, passing by, changed in suspend and masked,
and with a removal sweep over 27 accesses.
T3 covers wake triggers, event values, the cover preset and hold timing, with the debounce deadline
proved in `halos-gpio`. The WASI demo debounces a tap. No physical tests.

Debug x86-64 Send futures with three simulated keys occupy 448 bytes
for start and resume and 432 for service.
