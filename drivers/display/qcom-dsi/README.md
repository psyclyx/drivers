# pure-qcom-dsi

## Scope and Linux files

Qualcomm 6G DSI v2.4 host, D-PHY v3 and 10 nm PLL. Register layouts
and sequencing come from the
[Qualcomm DSI sources](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/display/msm/dsi)
in `dsi_ctrl_hw_cmn.c`, `dsi_ctrl_hw_2_2.c`, `dsi_ctrl.c`, `dsi_display.c`,
`dsi_phy.c`, `dsi_phy_hw_v3_0.c` and `dsi_pll_10nm.c`.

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
feedback and divider bounds. Forty-eight tests and eight Kani harnesses.
`Host::with_config` and `PhyModel::new` support independent identity,
FIFO and lane settings.
Both models retain initial settings across injection and removal.
Debug x86-64 Send futures measure 320 bytes for stop, 368 for flush,
616 for transfer, 424 for PHY enable, 264 for lane reset, 448 for
lock, 168 for unlock and 352 for ULPS. Suspend, restore, resume and
abort_sleep measure 424, 512, 424 and 584 bytes. Criterion builds
frame and packet setup. The demo is `qcom_dsi_wasm_demo`.

Single-link D-PHY operation, external clock or local PLL with a
19.2 MHz reference, exact nominal divider ratios and one DSC slice
per packet. Split displays, C-PHY, non-embedded bulk DMA, seamless PLL
retuning and external clock-tree programming are outside this driver.
The model checks scheduling and shadow latches. It completes valid
commands immediately. Electrical margins and line timing need hardware.
