# pure-qcom-cc

## Scope

Qualcomm Holi GCC and DISPCC. The GPL-2.0-only tables follow
[gcc-holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/gcc-holi.c),
[dispcc-holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/dispcc-holi.c) and
[vdd-level-holi.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/vdd-level-holi.h). Implements
[Fabia and Agera PLLs](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-alpha-pll.c),
[RCG2 roots and serial DFS](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-rcg2.c),
[branches](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-branch.c), dividers and block resets.

188 GCC bindings include the three QUP vote bits written directly by
the vendor probe. Seven header-only bindings are holes. All 23 DISPCC
bindings are implemented. This block has no GPU clock controller.

## Layout and ownership

`tree`, `gcc` and `dispcc` describe the two controllers. `wire` handles
fractional and half-integer division. `plan` resolves leaves to parents,
checks shared rates and computes per-rail minima. `transition` raises
rails, parks affected roots, updates parent PLLs, switches muxes and
then retires old votes. Register sequences and deadlines live in
`hardware`. The controller holds committed and proposed plans to allow
recovery even if an asynchronous vote was interrupted.

## Integrating

Use a controller per window and a clock manager for shared consumers.
Supply dedicated CX and MX slots via `Rails` on one transport. Provision
firmware-only PLLs first. The Holi tables assume 19.2 MHz XO. Supply
external display clock rates with `Inputs` and hold those sources for
the lifetime of their consumers. To change them, release the affected
roots first. Use `protect` before startup for gates feeding regulator
access. Only the hardware's critical gates are automatically held.

Ordinary `Demand::Rate` requests are minima. For a peripheral with a
clock ceiling, call `Block::table_floor(id, max_hz)` to select the
largest supported frequency at or below the limit before voting.
For example, the GCC SDCC1 apps output can supply 50 MHz for a
52 MHz ceiling while a 52 MHz minimum rounds up to 100 MHz.
Keep the client quiescent until `Controller::rate` confirms the actual
clock is within the limit. This lookup uses static discrete roots or
their output branches, and excludes DFS and DSI ratio clocks. See
[qcom_find_freq_floor](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/common.c).

With adoption enabled, startup keeps boot gates and PLLs voted until
`sync`. Serial engines in hardware DFS mode use the selected
`dfs_index` in SE_GENI_CLK_SEL. `rate` reports the currently selected
hardware frequency while `target` reports the requested operating point.
The peripheral must be quiescent while changing its DFS index.
Use `pulse` for a timed block reset. If a future is cancelled, retry the
same ID to complete the pulse. An unconfirmed assertion requires
`restore`. Separate `reset` calls leave interval timing to the host.
The controller rejects other changes while a pulse is pending.
`restore` waits out any interrupted reset, gate or PLL interval, releases
the pending reset and replays the committed plan after supply recovery.
The [reset driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/reset.c)
specifies the assertion period and readback.

## Clock measurement

The [Holi mux list](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/debugcc-holi.c)
and [reference counter](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-debug.c)
cover 112 GCC bindings, 14 DISPCC clocks, three CPU and L3 inputs, seven
internal signals and a memory period register. `meter::Meter` shares
register mappings with the controllers. Reserve the measurement muxes,
hold the XO vote and powered domains and serialize measurement against
rate changes. The caller can leave the source off to check for a stopped
clock. Equal short and long counts report zero hertz. MCCC uses its
dedicated period register.

The driver restores muxes, dividers and gates before returning a result.
If the future is cancelled, await `restore` before releasing the resource
reservation. Restoration also completes the required counter reset pulse
if cancellation occurred while reset was asserted.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Clock quantization and counter wrap | Branch controls and reset sequencing | Register widths and debug routes |

32 tests including 381 table rates, all 132 branches, 23 block resets,
clock manager sharing, RPM rail integration, cancelled and failed rail
updates, ignored fractional divider settings, six stuck signal paths
and 319 GCC plus 98 DISPCC removal points. A PHY integration test drives the byte, half-rate interface,
escape, pixel and display engine clocks from the modeled DSI PLL and GCC,
including shutdown and changing input rates. Clock measurement adds 191 removal points. Five Kani proofs
cover field bounds, rate selection, routing and counting. The meter formula matched the
compiled kernel helper on 33,554,432 pairs spanning all 25-bit long
counts. Debug x86-64 futures over
the model measure 840 bytes for start, 896 for set, 816 for sync and
stop, 168 for a reset pulse and 864 for restore. Measurement uses 592 bytes. WASI programs and
measures a simulated UFS clock. Criterion covers
multiplier quantization and counter programming.

## Known gaps

Hardware validation of PLL lock timing, firmware DFS tables and
voltage transitions remains outstanding. Platform code owns the input
PHY PLL, GDSCRs, parent supply wiring and device-specific reset order.
