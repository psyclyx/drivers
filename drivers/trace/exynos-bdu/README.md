# Exynos bus debug unit

The BDU and TREX selector follow the filters, enable sequence and
shutdown commands in [exynos-coresight-etm-zuma.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-coresight-etm-zuma.c#L1225-L1340).
Supply a permitted BDU window, a TREX register offset in a shared
system controller, a trace ID and the desired fields. Hardware format
zero splits a 36-bit address across words. Format one compares the
path and RDWR fields. Set ignore mask bits to exclude those positions.

Prepare the sink with the BDU memory profile and the dedicated ETF
with the BDU FIFO profile in `coresight-tmc`. Supply any intervening
links, routing, authorization and clock votes in the host. The driver
leaves a busy route alone, stops monitor output before removing its
point and preserves a changed selector on conflicts. Quiesce the
source before draining or dismantling the trace path.

Eight tests include T1 masked comparisons and T2 power loss, busy
hardware, partial programming, selector conflicts, 60 removal accesses
and a logical transfer handed to an ETF and captured by an ETR model.
The model handles injected bus events without modeling proprietary
packet framing or physical bus traffic. Three T3 proofs check the
filter fields and trace point arithmetic. Comparison with the compiled
kernel source matched 1,966,080 filter and selector words. All tests
passed under Miri. The WASI demo filters a single transfer. No control
futures. Criterion builds without execution. No hardware test.
