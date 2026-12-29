# halos-qcom-csid1080

Qualcomm CSID 10.8.0, the CSI-2 decoder of the full (`qcom,csid1080`) and
lite (`qcom,csid-lite1080`) image front ends, as in SM8850. Model-only.

A new crate beside `halos-qcom-csid`: the CSID 5.3.0 there resets by strobe,
halts each path by itself and leaves buffer-done to its front end. This one
splits register and address updates, resets by command, and carries the
front end's buffer-done interrupts.

## Scope and Linux files covered

Paths are in the vendor camera kernel, under
`drivers/cam_isp/isp_hw_mgr/isp_hw/ife_csid_hw`.

- `cam_ife_csid_common_reg_v1.h`, `cam_ife_csid_lite_common_reg_v1.h`: the
  register maps, path rows and error masks of both variants.
- `cam_ife_csid_hw_ver2.c`: reset, receiver, path setup, register update,
  interrupts, timestamps and stop.
- `cam_ife_csid_common.c`: decode and container formats, wide channels.

Three pixel contexts, the phase detection path and five raw paths in the
full variant; one pixel and four raw paths in the lite one. Sources are
CSIPHY 0 to 14 and test pattern generators 0 to 2, D-PHY or C-PHY. Each
path takes two channels and up to four data types. Raw paths crop, unpack
and fire an epoch interrupt at a chosen line.

## Layout and ownership

`wire` holds the path tables and builds every register word before the
first access. `ctrl` sequences, `irq` acknowledges the interrupt tree with
one command, `regs` names the registers. No DMA.

The kernel leaves a path's output word, crop and epoch to the command
buffers of user space on this version (`CAM_IFE_CSID_CAP_SKIP_PATH_CFG1`,
`CAM_IFE_CSID_CAP_SKIP_EPOCH_CFG`). For raw paths this driver writes them
itself, with the bit positions of the same tables, because it has no user
space to wait for. The words of pixel paths are not in the tables; they stay
with the caller's command buffers and are refused here.

## Integrating

1. Power, clocks and the PHY first. Map `csid` or `csid-lite`.
2. Build a `Config`; set `buffers` to the done bits of the front end's
   driver and `crc_limit` to a hundredth of the frame height, as the kernel
   does.
3. `configure`, start the front end, submit its first frame, `resume`, start
   the sensor.
4. Feed `irq_handle().take_irq()` to `on_irq`. Hand `Events::buffers` to the
   front end. After each new frame there call `update` with `addresses`.
   `update_words` gives the same words for a command buffer.
5. `Events::failed` names paths that need a restart. A receiver fault ends
   the stream: stop the source, `configure` again.
6. Stop the sensor, then `stop`, then the front end.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Path tables, filters, crops, sources | T3 | Four Kani harnesses, two properties |
| Streams, updates, faults, resets | T2 | Nine scenarios on a model that decodes the path registers by itself |
| Audits and removal | T2 | Clean fence and sync audits, removal after each of 100 accesses, `Send` futures of 456, 288 and 424 B (configure, timestamp, stop) |

`qcom_csid1080_wasm_demo` sorts two exposures into two raw paths.

## Known gaps

- Dual decoders, sensor mode switching without a stop, line-based coupling
  of RDI 0 (LCR), offline mode, initial frame drop and early packet
  detection (EPD).
- Frame, pixel, line and interrupt subsampling patterns.
- Composition of more than one pixel context is programmed (`composite`) but
  its events are only reported as buffer-done bits.
- Clock voting by the camera CRM (DRV registers) and secure streams.
- Debug functions: packet capture, format measurement, performance counters,
  error vectors, test bus, domain ID.
- The lite table enables an overflow control register it gives no address
  for. It is not written.
