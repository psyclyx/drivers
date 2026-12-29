# halos-adc

`Voltage<B>` is a unipolar channel on a host-selected bus. Supply an
input identifier, the transport and the HAL. Each call performs a
new hardware conversion and returns prescaled microvolts. The provider
owns the deadline, calibration and recovery. Serialize conversions with
other users of the engine. An external transport parameter supports
ADCs sharing a PMIC bus with their clients.

`measure` reports the minimum, maximum and integer mean of one to 255
conversions. It propagates the first failure. `Window` checks inclusive
limits. `PullUp` converts a grounded resistance to or from the observed
voltage. Specify bias in microvolts and resistances in ohms. Check
open and short circuit conditions before interpolating a sensor curve.

Six tests and two Kani proofs cover T1 and T3 bounds and divider
arithmetic. The T2 model supports scripted values, failures, early
cancellation and removal. A WASI example reads a divider. Physical
calibration and settling requirements belong to the provider.
