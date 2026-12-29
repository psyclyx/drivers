# halos-qcom-sde13

Snapdragon Display Engine 13.0 of SM8850 with the first DSI interface in
command mode. Two mixers compose half of the panel each and two DSC 1.2
encoders send one stream. Two further paths send a scene to the
DisplayPort source or compose one into memory. The caller supplies the link, register windows
and buffers, and controls clocks, supplies, IOMMU, DSI
host, PHY and panel.

This is a separate crate from `halos-qcom-sde`. Revision 13 moves every
block, gives each rectangle of a pipe its own registers, replaces the
stage routing of the control path by source selectors in the mixer and
completes frames in another interrupt word. No register map is shared.

## Registers or firmware

The kernel also has a firmware interface (HFI) for this block. The device
tree of the phone (`infiniti`, board 24831) enables the register nodes:
`qcom,sde-kms` at `0x9800000`, both `qcom,dsi-ctrl-hw-v2.10`, both
`qcom,dsi-phy-v7.2`, the DSI, writeback and DP displays all have
`qcom,op-label = "hwio"` and `status = "ok"`. Their counterparts
`qcom,sde-kms-hfi`, `qcom,dsi-ctrl-hfi-hw-v2.10` and `qcom,dsi-hfi-phy-v7.2`
are `status = "disabled"`. `msm_drv.c` picks the interface by the compatible
string. This driver therefore writes registers.

## Clock and bandwidth votes

A plain RPMh vote does not suffice on this phone. The votes go through
CESTA, a hardware voter with one client per display path.

* The rate of `disp_cc_mdss_mdp_clk_src` can only be voted for.
  `dispcc-canoe.c` marks it `HW_CLK_CTRL_MODE` with `clk_rcg2_crmb_ops`,
  whose `set_rate` and `prepare` write no clock register but send a vote to
  the display resource manager (`clk_rcg2_vote_bw` in `clk-rcg2.c`). RPMh
  has no resource for it.
* The display node of the device tree lists no core clock. Only
  `qcom,sde_cesta@0x9bd8000` does, and it is enabled. `gki_canoedisp.conf`
  sets `CONFIG_DRM_SDE_CESTA`.
* With that node present `sde_core_perf_crtc_update` returns before the
  RPMh path. Bandwidth is then voted for through the same resource manager.
  The bus path of the display node only gets its fixed minimum at power-on.
* Linux programs the voter and a `CTL_CESTA_FLUSH` around every panel
  frame, and never shows a frame without it.

A software client of the resource manager could hold a fixed clock and
bandwidth. Linux does so while it sets the display up. No source shows
that frames work that way, so this crate does not claim it.

`halos-qcom-cesta` drives the voter. It returns a `Flush` that `hand_over`
of each path writes. `Monitor::arrange` also tells the client at which line
its votes may change. Without `hand_over` this crate writes none of these registers,
as for a display whose clock the bootloader left on.

## Scope and Linux files

`android_kernel_oneplus_sm8850-modules`, `display-drivers/msm/sde`:
`sde_hw_sspp_v1.c`, `sde_plane.c`, `sde_hw_util.c`, `sde_formats.c`,
`sde_hw_lm.c`, `sde_crtc.c`, `sde_hw_ctl.c`,
`sde_hw_dsc_1_2.c`, `sde_encoder_dce.c`, `sde_hw_intf.c`,
`sde_encoder_phys_cmd.c`, `sde_vbif.c`, `sde_hw_top.c` and
`sde_hw_interrupts.c`, `sde_encoder_phys_vid.c`, `sde_encoder_phys_wb.c`,
`sde_hw_wb.c` and `sde_hw_pingpong.c`. Block offsets and QoS levels are those of
`canoe-sde-common.dtsi`.

* DMA0 to DMA5, one unscaled rectangle each, linear 8888, 2101010 and 565
  or UBWC 8888 and 2101010, crop and both reflections.
* VIG0 to VIG3 for video, from the same formats and NV12, NV21, NV16, NV61,
  P010, YUYV, UYVY and three-plane 4:2:0. NV12 and P010 also with UBWC,
  as is the packed ten-bit TP10. They scale from 4:1 to 1:20 in each
  direction with the bilinear filter that Linux uses without tables from
  user space, and convert BT.601, BT.709 and BT.2020 to RGB. The conversion
  for limited BT.601 is the table of Linux.
* CTL0, LM0 and LM1 with eleven stages, ten-bit alpha, solid fills and
  their exterior, split at the seam between the mixers.
* PP0 and PP1, DSC0 and DSC1 as a multiplexed pair with one slice each.
* INTF1 with the wide bus, tear checker, auto-refresh and a refresh rate
  change between two frames.
* `Monitor`: CTL1, LM2 and LM3 with their merger, and INTF0 with its
  timing engine for `halos-qcom-dp`. One mixer up to 2560 columns, two up to
  5120, one or two pixels per clock.
* `Writeback`: CTL2, LM4 and LM5 with their merger, and WB2. Single frames
  into a rectangle of a linear 8888, 2101010 or 565 buffer, always opaque.
* VBIF memory types, read limits, priority levels, halt and errors for
  the clients of the owned pipes only.

## Integration

Call `handoff` first. If the bootloader's display is live, keep its memory
reserved until `stop` returns. Then `reset`, `configure`, enable the DSI
host and panel, and submit. Use the same `dsi::Link` for this crate and
`halos-qcom-dsi` with `Core::V2_10`. Set `Config::bank` by memory type.

The panel's tear signal is connected right after the first start, as in
Linux. Keep both the old and the new buffers mapped until `poll`, `finish`
or `on_irq` reports completion. After a timeout or fault, use `recover`.
A failed or cancelled `stop` has not released any buffer. Retry it with
clocks on. To change the refresh rate, wait for completion, then call
`retime`, switch the panel and set the DSI clock before the next frame.

`Pipes::ALL` are the DMA pipes. Add `Pipes::VIDEO` or single video pipes to
the set of a path that shows video. Scaling down needs a higher core clock
than the raster, up to four times. The caller votes for it.

Give each path its own pipes. The paths share interrupt enables and bus
words: never run a setup, stop or recovery of two paths at once. For a
monitor, start the video of `halos-qcom-dp` first and pass the same mode and
clock factor to `Monitor`. To end, call `idle_video` of the
source, stop `Monitor`, then return the pixel clock with `stop_video`. If the
clock is already gone, `stop` waits for two blanks in vain, then halts the bus
clients, which frees the buffers.

## Verification

Model-only. No hardware has run this code.

| Tier | Coverage |
| --- | --- |
| [T1](tests/) | 5 properties: layer bounds, tile storage, encoder latency, conversion coefficients, scaler steps |
| [T2](tests/) | 45 tests: register image of the panel, sampled scenes across the seam, firmware takeover, faults, timeouts, lost writes, removal at every access, a monitor beside the panel, pictures composed in memory, frames with hardware votes on all paths, nine YUV formats that show the same picture on all paths, scaled and mirrored RGB |
| [T3](src/proofs.rs) | 7 Kani harnesses: blend factors, pipe masks and windows, drain mask, scaler steps for sizes below 64, split fills, raster lines for all widths, raster frames for totals below 64 |

The model keeps shadow and live banks, starves a halted client and samples
linear pixels from simulated memory with its own bilinear scaler, color
conversion and ten-bit blending. The rounding of the real scaler is not
known. DSC and UBWC are checked only as register values. The futures of `reset`, `configure`,
`commit`, `stop` and `recover` use 392, 424, 288, 360 and 464 bytes in a
debug x86-64 build with `ZeroMmio` and `NopHal`. `start`, `finish` and
`stop` of a monitor use 528, 256 and 512 bytes, `start`, `write` and `stop`
of the writeback path 544, 272 and 536.

## Known gaps

* Scaler tables from user space, detail enhancement, inline rotation, and
  the color processing of the video pipes, including HDR tone mapping.
* Interlaced pictures and lossy UBWC.
* Second rectangles, 3D merge, DSC with two slices per encoder, DSC 1.1,
  uncompressed panels, panels in video mode, INTF2, and the second
  DisplayPort stream on INTF3.
* DSPP color, demura, SPR, rounded corners, dither and LUT DMA. Linux
  enables sub-pixel rendering for the pentile production panels, so colored
  edges will differ from the stock image.
* Auto-refresh together with hardware votes, uidle, system cache, hardware fences, partial update,
  secure sessions, signatures.
* Dither. A monitor with six or eight bits per component gets truncated
  ten-bit pixels.
* Concurrent writeback of a live display, UBWC and YUV destinations, and
  rotation by the writer.
