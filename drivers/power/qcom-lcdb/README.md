# halos-qcom-lcdb

PM6150L LCD bias supply, based on
[qpnp-lcdb-regulator.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/regulator/qpnp-lcdb-regulator.c).
The LDO and negative charge pump share one enable and boost voltage.
Pass absolute µV for both outputs. The caller combines panel requests,
selects any startup ramp and handles the external touch-wake pin. A live
firmware configuration can be adopted without writes. An already armed
external enable must be released before handoff.

One `regulator::Level` vote controls the configured pair. Level one
requests both rails and zero withdraws them. Program the setpoints
after `start` and before voting. On cancellation recover the provider
bus and withdraw. A withdrawal from `Changing` performs a full stop.
Restart and restore the profile before enabling again.

A short is confirmed twice before forced discharge and restart. After
the configured number of restarts, the caller must clear the lockout
after the quiet interval. The controller keeps a private snapshot of
each modified wake register, including the boost debounce field. Retry
`stop` if the transport fails during restoration.

| Coverage | Verification |
| --- | --- |
| DAC codes, boost, coupled steps | T1 properties and all 1,024 start/end pairs, T3 selector and progress proofs |
| Timing, current limits, wake restoration, protection | T2 SPMI target, startup timeout and discharge cancellation, WASI demo |
| Bus access and loss | T2 PMIC arbiter audit with every removal boundary |

x86-64 debug futures in bytes over the arbiter are 856 for start, 944
for configure, 1000 for enable, 800 for touch wake, 1064 for the worker
and 896 for stop. The model represents startup by comparator probes.
Other LCDB revisions, analog timing and physical panel validation are
outside this model. The selector bench is compile-checked only.
