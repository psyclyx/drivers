# pure-qcom-dsi

## Scope and Linux files

Qualcomm 6G DSI host with its D-PHY and PLL, in two generations.

| Hardware | Selected by | Linux |
| --- | --- | --- |
| Host v2.4 (Holi) | `Core::V2_4`, the default | `dsi_ctrl_hw_cmn.c`, `dsi_ctrl_hw_2_2.c` |
| Host v2.10 (SM8850) | `Core::V2_10` | the same files, `dsi_catalog.c` |
| D-PHY v3, 10 nm PLL | `Phy` | `dsi_phy_hw_v3_0.c`, `dsi_pll_10nm.c` |
| D-PHY v7.2, 3 nm PLL | `v7::Phy` | `dsi_phy_hw_v7_2.c`, `dsi_pll_3nm.c` |

The host is one register block with a few differences by version, so v2.10 is
a row of it. The PHYs share only their lane protocol. Each has its register
map, its sequences and its PLL, and `phy::Retain` is what the host needs of
either for link retention. `dsi_ctrl.c`, `dsi_display.c` and `dsi_phy.c` are
the common callers. The first generation follows the
[Qualcomm DSI sources](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/display/msm/dsi),
the second `display-drivers/msm/dsi` of the OnePlus SM8850 modules.

The host implements `dsi::Dsi`. Short writes and up to 60 payload
bytes use the pattern FIFO. `with_dma` extends the embedded path to
252 bytes and accepts PPS uploads. Readback sets the maximum return
size in steps of 10 then 14 bytes. Reads larger than 10 bytes require
a peripheral register with repeatable contents, since the controller
retains only the last 16 wire bytes. Each read batches its maximum-return
prefix and read header into one trigger. Only the read requests turnaround.
A write with `last` clear may join subsequent FIFO writes in one trigger.
The host copies each pending descriptor into its own staging array.
It sends on `last`, capacity, a signaling mode change or an explicit
`flush`. Commands requiring turnaround and larger DMA transfers close
prior batches and execute separately. Do not change the stream or
trigger a frame with `pending_bytes()` outstanding. A failed preflight
leaves earlier valid writes pending. A successful `stop` discards them.

With video enabled the host schedules
each transfer inside the vertical front porch, as in
`dsi_configure_command_scheduling`. `set_schedule_line` overrides the
first-line default.

## Integration

Map the host, PHY and PLL windows. Constructors perform no I/O.
Power the domain, clocks and regulators before calling `version` or
starting handoff. Set `Timeouts` and `PhyTimeouts` for the host and PHY. Stop any display source, call `Controller::stop` and
unlock the PLL before resetting the PHY. Supply matching lane maps,
the panel's 12 PHY timing bytes, drive settings, and blanking rules.
Enable the PHY and lock its PLL with the desired lane and interface pixel
clocks. Supply the optional spread-spectrum parameters separately.
`Clocks::video` can derive the nominal pair for a video link and a
caller-supplied lane rate, including compressed active regions.
Use `Plan::nominal` for the requested DISP_CC rates. `Rates::byte_intf`
accounts for the v3 interface divider. `Phy::clock_rates` decodes a
running PLL including the fractional feedback rounding. It reports
the base frequency before spread modulation.

For continuous splash take exclusive ownership of the running display
after the previous owner posts and completes its last frame. Ensure no
shadow updates are outstanding. Keep clocks, supplies and mappings live.
Supply matching settings to `Phy::adopt` with the local PLL and
`Controller::adopt` with the expected `Revision`. Both check live
programming without register writes. Use `Controller::inherit` when
boot firmware chose other lane, timer, signature or error mask settings. The host accepts single-link video
with idle command engines. It preserves IRQ enables and a pending frame.
Drain old events before a mode change. If the command gate was closed,
the first command opens it. Verify the display source and panel separately.
Keep the old frame mapped through replacement or drain. If a check
fails, drain the source, stop the host and follow normal reset.

Start the host, initialize the peripheral with DCS, upload PPS for DSC,
then start the display source and call `stream`. A command-mode source needs a frame
trigger. Serialize frame IRQ snapshots and packet transfers. Stop
the source and drain before gating the PHY. Retain DMA mappings
through command completion or a successful reset, including on timeout.
`into_parts` returns the supplied mapping and handles.

Retry `stop` after an interrupted host or PHY reset with the same
monotonic clock. It finishes the PHY reset pulse and settling delay,
releases the FIFO reset and restores the original clock gates. The
controller verifies engine and clock gates and static interrupt masks
by readback. Deferred interrupts have no effect after shutdown starts.
Keep the display source and mapped storage quiescent through recovery.
If `pll_state` is `Locking` or `Stopping` after cancellation, run
`unlock` first. It completes both PLL bias holds from their posted
edges. A lane reset left in `Resetting` can be retried. For standalone
`Phy::ulps` repeat the interrupted direction or call `settle_ulps`
before teardown.

For fixed-clock refresh changes derive each new timing with
`Link::with_vfp_refresh`. Deliver pending frame notifications before
calling `mode_set`. Update the source with the same link. Wait for
`take_irq` to report a fresh video boundary before submitting commands
or another change. The host blocks them while `timing_pending`.
Stop and reinitialize the link if the frame fails to arrive.

### Host v2.10 with the v7.2 PHY

Set `Config::core`. The host then takes compressed command streams 48 bits at
a time, sends ten-bit streams as RGB101010 and leaves lane routing to the PHY.
`source_paced` is for a panel whose frames the display processor starts on its
own tearing check. Put `set_command_window` around the command sets which the
panel wants scheduled, for the OnePlus 15 panels line 1 and 10 lines.

1. `Controller::stop`, then `v7::Phy::enable` and `reset_lanes`.
2. `v7::Phy::lock` with the rate and format of the link. `Plan::nominal` has
   the rates for DISP_CC, whose pixel clock generator also has to apply
   `Pixel::ratio`.
3. Turn on the link clocks in DISP_CC, then `v7::Phy::resync`.
4. `Controller::start`, the panel, then `stream`.

Each timing of a panel has its own lane rate and PHY timing bytes. `retime`
takes them while the PHY is off. After `Controller::collapse` await
`v7::Phy::settle_ulps` before the supply goes.

## Optional link retention

Map the DISP_CC_MISC word as a separate window for `power::Power`.
The window can alias the display clock controller. Serialize it under
the caller's clock-bank lock with both DSI links and clock or power
changes. The per-link updates preserve sibling controls and verify
posted writes. Select automatic gates with `Power::gates` while clocks
are live. Keep them disabled for a forced high-speed clock.

1. Drain the display source, stop streaming and finish panel commands.
   With register and link clocks on, call `suspend` to drain, mask IRQs,
   enter ULPS and turn off automatic gating. The caller can then stop
   branch clocks and unlock the PLL.
2. To retain the link over domain power loss call `collapse` with register
   access still live. It stops lane blocks and masks PHY reset. The platform
   owns global FreezeIO assertion, power and clock sequencing.
3. After power returns, enable the register bus and low-power clocks.
   Call `restore` to reprogram the link, reassert ULPS under the clamps,
   unmask PHY reset and pulse the lane 3 FreezeIO release. Omit steps
   2 and 3 for shallow retention.
4. Restore the PLL and high-speed clocks, then call `resume`. It resyncs
   the FIFO, exits ULPS and restores the clock request, gates and IRQ
   mask. The caller can now wake the panel and restart streaming.

Retry an interrupted phase with the same windows and monotonic clock.
The default 100 µs entry, 1 ms wake and 100 µs exit settling intervals
retain their original deadlines. To return to a cold start, restore
supplies and register clocks, keep the PLL off under clamps and call
`abort_sleep`. Then unlock the PLL and disable the PHY.

## Verification and gaps

T1 register images, divider bounds and arbitrary replies. T2 FIFO and
DMA, DSC, frame interrupts, lane routing, ULPS, lost lock, stalled
commands, malformed replies and overlapping readback over a modeled
DSI bus. Removal and audit sweeps exercise 190 host accesses and
252 PHY and PLL accesses. Continuous splash adds 45 host reads and
170 PHY and PLL reads. The combined power model exercises 575 accesses
through collapse, restore and wake. Tests cancel resets, lock, shutdown,
commands and ULPS transitions. They also exercise ignored divider, PLL,
clock, clamp, interrupt mask and engine writes.
Comparison against the compiled LineageOS PLL helpers matched the
order and values of 10,475,419 initialization and rate writes over
25,001 VCO targets and six spread settings. T3 proofs cover header
layout, alignment, FIFO capacity, readback progress, video scheduling,
feedback and divider bounds. The v7.2 tests drive host, PHY and PLL with the
link of the OnePlus 15 panel through start, a scheduled command, collapse and
wake, with removal at each of 781 accesses, and compare the dividers with the
tables of `dsi_pll_3nm.h`. Fifty-six tests and eleven Kani harnesses.
`Host::with_config` and `PhyModel::new` support independent identity,
FIFO and lane settings.
Both models retain initial settings across injection and removal.
Debug x86-64 Send futures measure 320 bytes for stop, 368 for flush,
616 for transfer, 424 for PHY enable, 264 for lane reset, 448 for
lock, 168 for unlock and 352 for ULPS. Suspend, restore, resume and
abort_sleep measure 424, 512, 424 and 584 bytes. With the v7.2 PHY
enable takes 632, lock 464, unlock 160, disable 120, suspend 448, restore 720
and resume 448 bytes. Criterion builds
frame and packet setup. The demo is `qcom_dsi_wasm_demo`.

Single-link D-PHY operation, external clock or local PLL with a
19.2 MHz reference, exact nominal divider ratios and one DSC slice
per packet. Split displays, C-PHY, non-embedded bulk DMA, seamless PLL
retuning and external clock-tree programming are outside this driver.
Of v7.2 there is no C-PHY, split link, PLL shared by two PHYs, takeover of a
running link or change of the rate in a running frame (`dyn_refresh`). The host
has no null packet insertion and no compressed video on the wide bus. A command
stream that the firmware left on is stopped and set up anew.
The model checks scheduling and shadow latches. It completes valid
commands immediately. Electrical margins and line timing need hardware.
