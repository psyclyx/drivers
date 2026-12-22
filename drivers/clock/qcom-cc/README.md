# pure-qcom-cc

## Scope

Qualcomm Holi GCC, DISPCC and GPUCC. The GPL-2.0-only tables follow
[gcc-holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/gcc-holi.c),
[dispcc-holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/dispcc-holi.c),
[gpucc-holi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/gpucc-holi.c) and
[vdd-level-holi.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/vdd-level-holi.h). Implements
[Fabia and Agera PLLs](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-alpha-pll.c),
[RCG2 roots and serial DFS](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-rcg2.c),
[branches](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clk/qcom/clk-branch.c), dividers and block resets.

188 GCC bindings include the three QUP vote bits written directly by
the vendor probe. Seven header-only bindings are holes. All 23 DISPCC
bindings are implemented, and all 15 GPUCC bindings with its one reset.
A script compared the GPUCC table with the vendor source as 78
normalized facts: PLL trims, offsets, mux inputs, frequencies, voltage
corners, gate protocols and the reset. All 78 matched.

## Layout and ownership

`tree`, `gcc`, `dispcc` and `gpucc` describe the controllers. `wire` handles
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

## Graphics clocks

The core clock is half of PLL0, which is locked again at every rate
change. A change runs in this order: raise MX, CX and GX, close gates
that go away, park the generator on the crystal, load the PLL and wait
out its settle time, switch the generator back, open gates, lower GX, CX
and MX. Linux only parks the generator when it disables it and loads a
live PLL under it, so this is stricter. An idle generator still selecting
a PLL that is about to move or stop is parked too, with MX raised first,
because it runs at an unplanned rate while it moves.

A change can be dropped at any wait. The controller then reports
`Changing`, the higher of the two sets of levels stays voted and
`restore` returns to the last committed rate, after which the change can
be repeated or the block stopped. `restore` can itself be dropped and
repeated. After a failed step the same applies from `Failed`.

Use `GpuRails` for the third rail. `Rails` refuses it. Give
`Inputs::gpu_gpll0_div` the rate of GCC_GPU_GPLL0_DIV_CLK_SRC while that
clock is held, or the GMU's 200 MHz is refused. `set_retention` sets what
the core branch keeps powered. It is not replayed after power loss: set it
on each power up and clear it before the shader block goes down. Turn the
CX and GX switches of `pure-qcom-gdsc` on before the core gate opens.
[gpu_power.rs](tests/gpu_power.rs) runs the whole order.

Retention, the unnamed probe word at 0x1538 and the frequency limiter
interrupt clear are flushed but not compared, like Linux.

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

49 tests including 389 table rates, all 143 branches, 24 block resets,
clock manager sharing, RPM rail integration, cancelled and failed rail
updates, ignored fractional divider settings, six stuck signal paths
and 319 GCC, 98 DISPCC and 271 GPUCC removal points. A PHY integration test drives the byte, half-rate interface,
escape, pixel and display engine clocks from the modeled DSI PLL and GCC,
including shutdown and changing input rates. Clock measurement adds 191 removal points.

The GPUCC model keeps its own offsets, mux inputs and voltage corners. It
records a PLL changed or stopped under a generator selecting it, a switch
to an unsettled PLL, a register rewritten while its last change was
pending and a rail below what the running clocks need. The tests cover all
49 rate pairs at two hardware latencies, 584 recoveries from a change
dropped at each of its waits, 193 with the recovery dropped as well, and
optional register bits left unimplemented. With the GCC and power switch
models attached, 144 more recoveries and 679 removal points cover the
domain from dark to drawing speed and back.

Six Kani proofs cover field bounds, rate selection, routing, counting and
the graphics rate and rail relation. The meter formula matched the
compiled kernel helper on 33,554,432 pairs spanning all 25-bit long
counts. Debug x86-64 futures over
the model measure 912 bytes for start, 968 for set, 888 for sync and
stop, 168 for a reset pulse, 936 for restore and 240 for retention. Measurement uses 592 bytes. WASI programs and
measures a simulated UFS clock. Criterion covers
multiplier quantization and counter programming.

## Known gaps

Hardware validation of PLL lock timing, firmware DFS tables and
voltage transitions remains outstanding, including every GPUCC sequence.
The debug meter has no GPUCC routes. Platform code owns the input
PHY PLL, GDSCRs, parent supply wiring and device-specific reset order.
