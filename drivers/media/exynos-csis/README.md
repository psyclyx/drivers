# halos-exynos-csis

Samsung CSIS 5.4 and 8.0 camera link and output routing, plus a separate
four-bank IRQ view for externally programmed receivers.

## Scope and Linux files covered

The register layouts and link control follow Samsung's
[5.4 definitions](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/csi/is-hw-csi-v5_4.h),
[5.4 operations](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/csi/is-hw-csi-v5_4.c),
[8.0 definitions](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/csi/is-hw-csi-v8_0.h) and
[8.0 operations](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/csi/is-hw-csi-v8_0.c).
[Sensor types](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/include/exynos_is_dt.h) and
[stream setup](https://raw.githubusercontent.com/jgudec/android_kernel_samsung_exynos2200/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/is-device-csi_v4.c) define interleave,
DPCM, parallel transfer and pixel alignment. The GS event view uses
the INT0, INT1, FS and FE banks exposed by
`soc/gs/include/dt-bindings/lwis/platform/zuma/isp_fe.h`. The receiver
and downstream image DMA are separate hardware contracts.

## Layout and ownership

- `wire` encodes packet filters, lane selection and stream dimensions.
- `regs` declares one link context. `ctrl` manages reset, programming,
  active shadow readback and bounded quiescence. `irq` captures and
  acknowledges all observed event bits and retains detailed failure reports.
- `model` emulates timed reset, register shadowing, input packet selection,
  concurrent streams, line events, frame counters and malformed frames.

A single owner serializes configuration and state changes. There is no
DMA allocation. The caller owns the PHY and downstream path.

## Integrating

Configure the same `csi2::Link` at the PHY and CSIS. Supply a revision,
link, interleave mode and at least one local output. A stream maps an
input VC and data type to one local output register set. The register
banks cover six or ten outputs respectively. Platform exposure and the
number of connected consumers can be smaller. The five-bit sensor
VC is independent of the local index. The driver rejects ambiguous
filters before touching the link.

For a packet group from `csi2::frame::Multiplex`, pass the plan and a
corresponding array of distinct unused output indices to `Config::route`.
The receiver checks lane order, filter collisions and dimensions.
`Stream::packets` uses pixel width for RAW and byte width for embedded
and user-defined streams. The latter preserve their wire data types.
For a sensor-specific packed stream, interpret the payload after capture
using the confirmed sample format.

With clocks, supplies, PHY and consumers ready, call `start` before
enabling the source. Alternatively use `prepare` then `enable`. Poll
the owner or pass snapshots from `irq_handle().take_irq()` to `on_irq`.
Drain the IRQ handler before switching modes or resetting. In polling
mode `wait_frame` coalesces events across outputs. Use `wait_frames`
for all frame ends in a mask. These waits report hardware flags and do
not establish cross-channel frame identity. Read `frame_count`
for the wrapping hardware counter. Frame and lane-idle timeouts leave
the link running. A packet or channel error stops forwarding. Use
`last_fault` for the complete snapshot and `recover` to reset after
quiescing the sensor. Call `stop` before releasing the receiver PHY.

If another component owns configuration, `IrqHandle::events` needs
only the context mapping and compatible IRQ layout. It reads and
acknowledges the four event banks and leaves all masks, clocks, version
and additional diagnostics to that owner. Give each status bank one
interrupt owner. The full controller checks the major and minor version
before writing hardware.

The [staged C-PHY](../exynos-csiphy/README.md#staged-gs-three-trio-receivers)
and [RAW10 integration](../google-lwis/tests/camera.rs) use a simulated
8.0 receiver. Confirm the link layout independently before using the
full controller. In particular, the [Samsung 8.0 register table](https://github.com/jgudec/android_kernel_samsung_exynos2200/blob/286c7160b9bcd9d6eaf6c9c3c89a1cb19cbaad93/drivers/media/platform/exynos/camera/csi/is-hw-csi-v8_0.h#L315-L324)
defines link offset 0x500 as the channel zero frame counter. The
community GS port [calls this offset LINK_START](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L31-L46)
and [writes it after enabling a companion](https://github.com/Trijal08/kernel-mainline/blob/0359cb5445ae4b6c4d6d9704851863d41f590a15/drivers/media/platform/samsung/zumapro-ispfe/zumapro-ispfe.c#L342-L358).
This driver uses the Samsung frame-count semantics exclusively.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Packing and status | T3 | Six Kani harnesses and five tests including two properties |
| Link | T2 | Sixteen model tests cover both versions, IMX858 and S5KGNK frame controls over HSI2C, packet damage, PHY integration, cancellation, errors, all-ones frame masks and counter wrap |
| Integration | T2 | Three tests for `Send`, fence and sync audits and 116-access surprise removal |

With `NopHal` and `ZeroMmio` on x86-64 debug, start, prepare, recover,
single and grouped frame waits, idle wait and stop futures measure 520,
480, 480, 312, 312, 232 and 440 B. `exynos_csis_wasm_demo` schedules a RAW12 frame and receives
it via a packet filter. The Criterion target compiles an IRQ case.
No benchmark results are available.

## Known gaps

This driver covers link and output configuration. A separate
[GS CSIS core](../google-lwis/README.md#csis-core-capture-and-replay)
handles the published WDMA, RDMA, EBUF and completion event tree.
The LWIS camera test carries packet bytes from this receiver to that
controller. The GS core has its own register layout. Do not infer
Samsung WDMA, BNS or VOTF routing from a link revision. The integration
layer supplies receiver mappings, routes, format programs and power. The model checks frame envelopes, lane-merged raw, embedded and user-defined
packets, CRC status and register effects.
It does not decompress pixels or model electrical effects. GS event
compatibility alone does not establish the full register revision of
a given link. Hardware validation remains outstanding.
