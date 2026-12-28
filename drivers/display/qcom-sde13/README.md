# pure-qcom-sde13

Snapdragon Display Engine 13.0 of SM8850 with the first DSI interface in
command mode. Two mixers compose half of the panel each and two DSC 1.2
encoders send one stream. The caller supplies the link, register windows
and buffers, and controls clocks, supplies, bandwidth votes, IOMMU, DSI
host, PHY and panel.

This is a separate crate from `pure-qcom-sde`. Revision 13 moves every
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

## Scope and Linux files

`android_kernel_oneplus_sm8850-modules`, `display-drivers/msm/sde`:
`sde_hw_sspp_v1.c`, `sde_hw_lm.c`, `sde_crtc.c`, `sde_hw_ctl.c`,
`sde_hw_dsc_1_2.c`, `sde_encoder_dce.c`, `sde_hw_intf.c`,
`sde_encoder_phys_cmd.c`, `sde_vbif.c`, `sde_hw_top.c` and
`sde_hw_interrupts.c`. Block offsets and QoS levels are those of
`canoe-sde-common.dtsi`.

* DMA0 to DMA5, one unscaled rectangle each, linear 8888, 2101010 and 565
  or UBWC 8888 and 2101010, crop and both reflections.
* CTL0, LM0 and LM1 with eleven stages, ten-bit alpha, solid fills and
  their exterior, split at the seam between the mixers.
* PP0 and PP1, DSC0 and DSC1 as a multiplexed pair with one slice each.
* INTF1 with the wide bus, tear checker, auto-refresh and a refresh rate
  change between two frames.
* VBIF memory types, read limits, priority levels, halt and errors for
  the clients of the owned pipes only.

## Integration

Call `handoff` first. If the bootloader's display is live, keep its memory
reserved until `stop` returns. Then `reset`, `configure`, enable the DSI
host and panel, and submit. Use the same `dsi::Link` for this crate and
`pure-qcom-dsi` with `Core::V2_10`. Set `Config::bank` by memory type.

The panel's tear signal is connected right after the first start, as in
Linux. Keep both the old and the new buffers mapped until `poll`, `finish`
or `on_irq` reports completion. After a timeout or fault, use `recover`.
A failed or cancelled `stop` has not released any buffer. Retry it with
clocks on. To change the refresh rate, wait for completion, then call
`retime`, switch the panel and set the DSI clock before the next frame.

## Verification

Model-only. No hardware has run this code.

| Tier | Coverage |
| --- | --- |
| [T1](tests/properties.rs) | 3 properties: layer bounds, tile storage, encoder latency |
| [T2](tests/) | 15 tests: register image of the panel, sampled scenes across the seam, firmware takeover, faults, timeouts, lost writes, removal at every access |
| [T3](src/proofs.rs) | 4 Kani harnesses: blend factors, pipe masks, drain mask, split fills |

The model keeps shadow and live banks, starves a halted client and samples
linear pixels from simulated memory with ten-bit blending. It checks DSC
and UBWC only as register values. The futures of `reset`, `configure`,
`commit`, `stop` and `recover` use 392, 344, 288, 328 and 432 bytes in a
debug x86-64 build with `ZeroMmio` and `NopHal`.

## Known gaps

* VIG pipes, scaling, YUV and inline rotation. The device tree does not
  give the scaler offsets.
* Second rectangles, 3D merge, DSC with two slices per encoder, DSC 1.1,
  uncompressed links, video mode, INTF2 and DisplayPort.
* DSPP color, demura, SPR, rounded corners, dither and LUT DMA. Linux
  enables sub-pixel rendering for the pentile production panels, so colored
  edges will differ from the stock image.
* CESTA votes, uidle, system cache, hardware fences, partial update,
  secure sessions, signatures, writeback.
