# halos-qcom-ppi

Qualcomm CSI PHY protocol interface v1.0 for a shared camera link.

## Scope and Linux files covered

The register and IRQ fields come from `cam_csid_ppi100.h` and
`cam_csid_ppi_core.h`. `cam_csid_ppi_core.c` supplies reset sequencing,
reference counting, FIFO error masking and the D-PHY and C-PHY module
values. All three slices are enabled in either mode. The PHY and decoder
apply the physical lane map.

## Layout and ownership

`wire` encodes the module and IRQ words. `regs` describes the 512-byte
aperture. `ctrl` owns reset, sharing, readback and recovery. Each
controller has one source and one serialized owner. The bridge has no
DMA or owned buffers. A cloned IRQ handle can acknowledge latched status
while the owner handles the resulting fault.

## Integrating

Supply power, clocks, mapping and `Config::new(lanes)`. Use `start` or
`acquire` for the first consumer and `acquire` for additional claims.
The mode stays fixed until all consumers release the bridge. Feed
`irq_handle().take_irq()` snapshots to `on_irq` or use `poll`. Drain
the handler around any reset. An overflow disables forwarding on all
three slices. Quiesce every user before `recover`. `take_overflows`
reports accumulated FIFO bits across recovery.

Use `release` after each claim. `stop` handles the last claim and also
cleans up an interrupted first start. A cancelled final reset keeps the
last claim until a successful retry.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Fields | T3 | Two properties and two Kani harnesses cover lane selection and IRQ decoding |
| Control | T2 | Five model scenarios for sharing, FIFO faults, stuck reset, version, readback, cancellation and removal |
| Integration | T2 | Three tests cover `Send`, fence and sync audits and removal over 45 accesses |

On x86-64 debug with `NopHal` and `ZeroMmio`, start, acquire, recover,
release and stop futures use 424, 448, 424, 448 and 424 B.
`qcom_ppi_wasm_demo` verifies sharing with a simulated FIFO. The
Criterion target compiles an IRQ acknowledgment case. No benchmark
numbers are available.

## Known gaps

The model uses caller-selected FIFO depth and completion timing. Physical
clock crossing, FIFO dimensions and rates require independent hardware
validation. The driver handles the v1.0 control and status path. Source
clock votes and routing between hardware blocks remain external.
