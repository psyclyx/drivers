# halos-exynos-color

Pure arithmetic and table formats shared by Samsung's display
preprocessor, MCSC image scaler and 2D compositor. The GPL-2.0-only taps are from
`display/samsung/cal_common/exynos_dpp_coef.h` in LineageOS's GS
kernel modules. All three engines consume signed 11-bit coefficients with
nine programmable phases. The source step has twenty fractional bits
on display channels and MCSC, and sixteen on the compositor. MCSC
uses rounded ratio thresholds in its own `Axis` planner.

Pass a source step to `Precision::filter`. The result indexes
`HORIZONTAL` and `VERTICAL` by reduction. Each tap has nine consecutive
phase values. `tap` converts a signed value to the field encoding.
For color transforms, supply a caller-owned `Curve`, check both axes
with `fits` and emit `pairs` in axis order. Each consumer validates
its own stage dependencies, signal ranges and mixer controls.

Seven tests cover exact tables, all phase sums, boundary selection,
signed reconstruction and transfer ordering. Four Kani proofs cover
selection, pair packing, signed tap decoding and curve limits. The
Criterion target builds packing and selection benchmarks. No timings
are reported. Hardware interpolation and calibration require separate
validation.
