# halos-gs-cooling

Cooling devices for Exynos CPUs, the ISP and GCIP accelerators.
The [accelerator controller](#accelerator-cooling) uses a caller's
firmware callback. CPU and ISP cooling follow
[exynos_cpu_cooling.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/thermal/samsung/exynos_cpu_cooling.c) and
[isp_cooling.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/thermal/samsung/isp_cooling.c).

Supply an ordered slice of `clock::OperatingPoint` values from the
calibrated CPU clock table. The caller owns all voltage and frequency
data, the choice of energy profile, and the policy for combining trip,
user and governor limits. State zero lifts this client's constraints.
Use one `clock::Manager` ceiling port per cooling client. If a clock
write fails or is cancelled, recover the clock provider, then the
manager, then call `Controller::restore`. This replays the last complete
set of CPU, shared cache and interconnect limits in dependency order.

`power::Power` converts an aggregate CPU load to mW and a thermal
budget to a state. Supply one utilization delta per online core.
Use ECT GEN matrices for optional static power. The caller can take
the maximum power from `state_power(0, sample)` and feed a thermal PI
budget back through `power_state`. The ISP uses a separate ECT THERMAL
table, normalizes both orders to fastest first and issues a notification
only on changes. A camera worker applies the rate limit.

## Accelerator cooling

Use `gcip::Table` for the caller's descending kHz and mW pairs.
The [common firmware driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/edgetpu/rio/drivers/edgetpu/gcip-kernel-driver/drivers/gcip/gcip-thermal.c)
defines three independent votes. A thermal governor takes a state or a
power budget. A host request takes an index and a notifier supplies a
clock ceiling. The highest state wins. Identical rates keep their
indices. When converting from a rate or a power budget, the first
matching state wins. Requests below the available range clamp to the
last point. `Table::requested(None)` reports zero when the device is off.

Use one `gcip::Controller` per firmware instance. Pass an async callback
to `apply` or `thermal::Cooling::cool` that calls the device's
`throttle` method. Pause holds a zero rate until resume. On error or
cancellation recover the device, then call `restore` to replay the
pending vote. Restore also applies the current state at a fresh start.
See the [Edge TPU](../../accel/google-edgetpu/tests/cooling.rs) and
[GXP](../../accel/google-gxp/tests/cooling.rs) tests.

A host-side comparison used the compiled Linux state, power and voting
routines and two published tables. All 15 points, 2,400,002 frequency
lookups, 16,386 budget lookups and 855 vote combinations agreed.

## Verification

T1 covers clock table validation, request order, integer power,
load, ASV calibration and frame-rate tables. Comparing six outputs
per sample against the compiled Linux power and frequency routines
matched one million synthetic samples, split evenly between coefficient
and energy-profile inputs. T2 covers partial changes, lost replies,
shared limits, a WASI demo and a simulated TMU PI request through CPU
DVFS and ACPM. The mailbox audit sweeps all 109 access positions.
T3 checks clock ordering, load range, nominal power and state selection.
Two additional proofs check accelerator vote priority and power budget
selection with repeated rates. The [accelerator tests](tests/gcip.rs)
cover invalid tables, acknowledgement loss, pause, replay and notification
ordering. All five GCIP cases also passed under Miri. The update and restore futures are Send and measure 120 and
56 bytes with the test callback on debug x86-64.
The x86-64 debug futures with the model take 408 bytes for `cool` and
`restore` and 456 for `stop`. Criterion is compile-only. Power accuracy
and physical thermal response are unverified.
