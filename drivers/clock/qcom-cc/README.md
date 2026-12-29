# halos-qcom-cc

## Scope

Qualcomm clock and reset controllers of two chips: Holi (SM4350) GCC,
DISPCC and GPUCC, and canoe (SM8850) GCC, TCSRCC, DISPCC with its
oscillator, GPUCC, VIDEOCC, CAMCC, CAMBISTMCLKCC and EVACC. `Block` names
one controller; the canoe ones carry the prefix `Canoe`.

### Holi

 The GPL-2.0-only tables follow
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

### Canoe

Same model of roots, branches and votes, so the same driver. Tables follow
[gcc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/gcc-canoe.c),
[tcsrcc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/tcsrcc-canoe.c),
[dispcc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/dispcc-canoe.c),
[gpucc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/gpucc-canoe.c),
[videocc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/videocc-canoe.c) as its probe patches it for revision 2,
[camcc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/camcc-canoe.c),
[cambistmclkcc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/cambistmclkcc-canoe.c) and
[evacc-canoe.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/evacc-canoe.c). The Taycan, Rivian and Pongo EKO_T PLLs
follow [clk-alpha-pll.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/clk-alpha-pll.c), the rest
[clk-rcg2.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/clk-rcg2.c),
[clk-branch.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/clk-branch.c) and
[clk-regmap-mux.c](https://github.com/LineageOS/android_kernel_oneplus_sm8850/blob/b41ca28f591b992d4a6141c14f253877a6f2420a/drivers/clk/qcom/clk-regmap-mux.c).

| `Block` | PLL | post | root | mux | divider | gate | rates | resets |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `CanoeGcc` | 5 | 1 | 46 | 5 | 2 | 108 | 437 | 37 |
| `CanoeTcsrcc` | | | | | | 4 | | |
| `CanoeDispcc` | 2 | | 27 | | 7 | 48 | 25 | 3 |
| `CanoeDispccMx` | 1 | | 1 | | | 1 | 1 | |
| `CanoeGpucc` | 1 | 1 | 2 | | 1 | 13 | 14 | 7 |
| `CanoeVideocc` | 4 | | 6 | | | 14 | 30 | 10 |
| `CanoeCamcc` | 8 | 10 | 27 | | | 68 | 81 | 8 |
| `CanoeCambistmclkcc` | 1 | | 8 | | | 8 | 24 | |
| `CanoeEvacc` | 1 | | 3 | | 2 | 6 | 7 | 4 |

The tables are generated. A harness compiled each vendor file, ran its
probe against a register stub and printed the clocks it would register. A
second program, sharing no code with the generator, brought that into the
form in which the compiled Rust tables were printed. All 558 lines were
identical: every PLL trim, offset, bit, mux input, frequency, corner, gate
protocol, reset and probe write. The counts above are asserted by
[canoe.rs](tests/canoe.rs).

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
`Config::new` picks the deadlines of the block's kernel.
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
CX and GX switches of `halos-qcom-gdsc` on before the core gate opens.
[gpu_power.rs](tests/gpu_power.rs) runs the whole order.

Retention, the unnamed probe word at 0x1538 and the frequency limiter
interrupt clear are flushed but not compared, like Linux.

## Canoe specifics

*Rails.* GCC votes on CX and MX, GPUCC on CX and MX, and the multimedia
controllers on MMCX, MXC and MX through `MediaRails`. Before DISPCC,
VIDEOCC, CAMCC, CAMBISTMCLKCC or EVACC is touched, MMCX must be on and the
controller's GCC interface clock running. The probe takes no vote for that.

*PLLs.* GCC's are set up by firmware and enabled through the shared vote
word. A Taycan PLL that starts first calibrates at a multiplier of its own,
so the rail is raised for that and lowered again after the lock.
`DISP_CC_PLL2` multiplies the 32 kHz sleep clock and is calibrated once at
start. The vendor labels its output 38.4 MHz. The real rate is 37.472 MHz
and `rate` says so.

*Parents.* `select` turns the PHY muxes of GCC between the PHY and the
crystal, at once and also while idle, as the PCIe and USB domains need. It
also picks the input of byte, pixel and DisplayPort roots. Set `Inputs`
first. A DisplayPort rate is matched by the nearest fraction, so it can be
slightly low. Byte rates remain minima, so ask for exactly the PHY's rate
or an even part of it.

*Resource manager.* The display engine root and its PLL, and in CAMCC
PLL3 to PLL5, `CSID`, `CPHY_RX`, the three `TFE` roots and the real-time
NoC root belong to the clock and resource manager hardware. A rate for one
is refused with `Unsupported::Managed`. Vote for it there, then open the
gates under it here with `Demand::Gate`.

*Gates.* A few gates stay open once opened, like in Linux
(`Block::kept`). The two free-running video and vision gates power their
memory first. A gate behind an idle network may keep reporting off, and its
network state is accepted instead.

Differences from the vendor driver: a Rivian PLL found running keeps its
trim, and pixel and DisplayPort roots bypass the pre-divider instead of
keeping the one they had.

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

67 tests. The Holi ones cover 389 table rates, all 143 branches, 24 block resets,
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

On canoe every table rate outside the resource manager is set and read
back on a model that notes a gate opened on a stopped source or unpowered
memory, along with every gate, reset and probe write. Further tests cover
PHY muxes, panel and DisplayPort clocks, calibration levels, the memory
handshake, five stuck signals on five controllers, 15 changes dropped at a
wait with their recovery dropped as well, and 1345 removal points over all
nine controllers. The ratio search is compared with brute force.

Eight Kani proofs cover field bounds, rate selection, routing, counting,
the graphics rate and rail relation, DisplayPort counters and ratio bounds. The meter formula matched the
compiled kernel helper on 33,554,432 pairs spanning all 25-bit long
counts. Debug x86-64 futures over
the model measure 1184 bytes for start, 1176 for set, 1096 for sync and
stop, 1088 for select, 168 for a reset pulse, 1256 for restore and 240 for
retention. The controller itself holds 5672 bytes. Measurement uses 592 bytes. The WASI demo
votes storage clocks on both chips and measures a simulated UFS clock. Criterion covers
multiplier quantization and counter programming.

## Known gaps

Everything here is model-only for canoe.

Canoe leaves out debugcc-canoe.c, which only serves measurement, and the
variants of the tables that the vendor probes apply to other chips and to
the first video revision. GPLL1 has no rate in the vendor source, so only
its gate use is supported and `rate` reads its registers. The votes of the
clock and resource manager are not placed by this crate. The graphics core
clock of canoe is run by the graphics management unit, not by a table here.
Its power switch is a row of `halos-qcom-gdsc`.

Hardware validation of PLL lock timing, firmware DFS tables and
voltage transitions remains outstanding, including every GPUCC sequence.
The debug meter has no GPUCC routes. Platform code owns the input
PHY PLL, GDSCRs, parent supply wiring and device-specific reset order.
