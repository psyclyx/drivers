# halos-google-bcl

The Google battery current limiter controls the ZumaPro divider banks
and arbitrates temporary clock ceilings on voltage, current and thermal
warnings. Register layouts follow
[zumapro-bcl.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/soc/google/zumapro-bcl.h).
The behavior follows
[google_bcl_core.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_core.c),
[google_bcl_util.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_util.c) and
[google_bcl_qos.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_qos.c).

## Wiring

Give each `Controller` one clock bank and a validated profile. Use a
PMU `syscon` view for gating status. Hold a domain power reference
during MMIO and call `resume` from the power notifier. A deferred stop
must complete when the bank comes back. A divider can restore the
firmware settings even after a lost write or power cycle. Only the
caller knows which external pins and voltage levels are permitted.

Supply normalized warning levels from GPIO and the PMIC drivers.
Take latched causes on the PMIC worker. Apply every warning in the batch
before acknowledging its parent. Pass the original sample time to the
governor. Repeated edges keep the first overload deadline and invalidate
older readings on the same line. A fresh low confirms release. Each ODPM
`Meter` takes 12 raw filtered currents from one meter bank. The PMIC
drivers own thresholds and analog setup.

Give the governor a `clock::Manager<_, N, Ceiling>` port for frequency
limits. Each row in the limit table uses the same caller-provided clock
IDs. Leave the optional ramp unset unless its three stages are valid.
Ceilings must be positive and may only increase or stay constant as
the limiter releases. The default matches the disabled ramp in
[google_bcl_sysfs.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_sysfs.c). Reconcile at every interrupt, sample and timer transition. A failed
request or dropped future requires clock-manager recovery followed by
`Governor::sync`. An overload deadline needs a separate wake-capable
timer and a host action. Shutdown, logging, modem signalling and
userspace policy belong to the caller.

## Verification

T1 covers encodings, masks and meter thresholds. T2 covers the six
register layouts, dispatch readback, gating and replay, simultaneous alerts, cancellation,
recovery and a MAX77779 to ACPM integration. The removal sweep and
ordering audit cover 62 divider accesses. Debug x86-64 futures with two
model clocks take 296 bytes for sync and 336 for stop. T3 checks the
divider aliases, alert masks and PMIC levels. A WASI example programs
a tensor bank. Criterion builds meter and aggregation benchmarks.
Hardware power timing and analog trip levels remain unverified.
