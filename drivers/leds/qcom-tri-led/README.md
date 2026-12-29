# halos-qcom-tri-led

Three PMIC current sinks with fixed brightness, blinking and patterned
PWM. Register ordering and optional shared boost control follow
[leds-qti-tri-led.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/leds/leds-qti-tri-led.c).
Supply a PWM provider and per-sink mapping. Physical colors are left to
the caller. Only the assigned enable bits are managed. A single command
can switch several sinks, including replacing a shared pattern.

Start the PWM bank before programming outputs. For LED2H0L12 the
optional PBS page is used on first enable and last disable. Serialize all
users of the shared control register. In case of cancellation or partial
provider failure, quiesce the sinks before recovering the PWM bank,
then stop the LED controller.

T1 checks brightness and bit positions. T2 runs the provider, sink
and PBS pages on a shared SPMI bus, with failed trigger and PWM writes,
pattern replacement, a WASI example and an arbiter removal sweep.
T3 verifies reverse bit mapping and blink arithmetic. Over the LPG
provider and PMIC arbiter on x86-64 debug, start is 760 bytes, set
1784, grouped apply 1648 and stop 1304. The duty preparation benchmark
is compile-only. Actual LED currents, pin muxing and the contents of
the firmware PBS sequence are outside the model.
