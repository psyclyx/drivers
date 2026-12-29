# halos-qcom-csid

Qualcomm TFE CSID 5.3.0 receiver and CSI-2 path decoder.

## Scope and Linux files covered

`cam_tfe_csid530.h` describes the register banks. `cam_tfe_csid_core.h`
and `cam_tfe_csid_core.c` provide the path format matrix, CID allocation,
reset, receiver setup, frame drop control, freeze diagnostics, timestamp
conversion, interrupts and shutdown. `cam_tfe_hw_mgr.c` provides
left/right split selection, coupled start and stop ordering, internal
halt handoff and master timestamp selection.

- Four physical selectors and four virtual channels. Matching VC and
  data type pairs reuse a CID. The hardware receives one common lane
  configuration. A platform capability can remove the IPP bank.
- IPP decodes RAW6, RAW8, RAW10 and RAW12, with optional inclusive
  crop, early EOF and local, master or slave halt mode.
- Three RDIs support opaque packet bypass and plain decoding of RAW6,
  RAW8, RAW10, RAW12, RAW14 and RAW16. Each RDI can skip initial SOFs.
- Independent long, short and C-PHY header filters. Receive event masks,
  stable 19.2 MHz timestamps, CRC, ECC and byte counts.
- FIFO overflow isolation and recovery per path. Receiver FIFO overflow
  or exceeding the reception error budget shuts down the receiver.

## Layout and ownership

`wire` validates the complete configuration and builds register words.
`regs` describes the decoder aperture. `ctrl` owns reset, halting and the
active path set. `irq` splits bounded status acknowledgement from the
owner's error handling and deferred starts. `stats` provides read-only
snapshots. The CSID forwards pixels on-chip and owns no DMA buffers.

## Integrating

1. Arrange power, clocks, interconnect, PHY and any PPI bridge. Pass the
   first 4 KiB of the frontend mapping to `Controller::new`. Supply the
   active zero-based PHY index and the same `csi2::Lanes` used to set
   up the PHY. This revision encodes a one-based selector. Supply the
   pixel pipe capability and an optional exact version check.
   For the third frontend on Titan 545, call the powered
   [CPAS TOP](../qcom-cpas) owner's `tfe2` method first. If `pixel_pipe()`
   returns `None`, skip the entire frontend and decoder. Otherwise set
   `Config::pixel_pipe` to the returned flag to respect RDI-only hardware.
   This check follows `cam_tfe_csid_hw_probe_init`.
2. Define routes in IPP, RDI0, RDI1, RDI2 order with `Config::route`.
   `Output::Packed` is byte bypass. The caller verifies the frontend
   can accept that payload. For dual frontends configure both pixel
   windows explicitly and use the appropriate master and slave modes.
   Set `Route::skip` explicitly for any required initial RDI frame drops.
3. Call `configure` with sensor traffic disabled. Prepare consumers
   before `resume`. `start` combines these operations for all paths.
   Enable sensors last. Start the slave before the master.
4. Use `poll` or deliver every `irq_handle().take_irq()` result to
   `on_irq`. Acknowledge in order and service the owner before the next
   SOF. A single latch cannot count multiple frames. Synchronize the
   interrupt handler before any control operations that poll completion.
   After a path overflow call `reset_path` and then `resume` for only
   that path. On receiver failure stop traffic and configure again.
5. Use `halt` at frame boundaries during normal operation. A slave
   requires its master's boundary command. Issue immediate halt for
   aborted frames. Quiesce sources, call `stop` and release resources.
   A cancelled setup or halt requires shutdown or a full reconfiguration.

## Two IPP receivers

`dual::Controller` binds two windows in left, right order. Build an
unrouted `Config`, choose one `csi2::PacketId` and provide `dual::Split`
with the active crop, the number of samples for the left output and
optional border samples for each side. The border extends the input
of its own processor inside the original crop. Arrange removal of
those samples before destination writeback. The split validates all
four inclusive-coordinate limits and checks the readable crop latches.

1. Configure both paths. Arm the paired [TFE](../qcom-tfe) write
   clients before resuming CSI traffic. The right IPP must accept
   external control before the left sends the linked resume.
2. Use the paired IRQ handle or polling exclusively. Acknowledge both
   physical sources from one serialized handler. Feed every nonempty
   snapshot to `on_irq`. It reports each IPP's events independently.
   The left IPP supplies the shared SOF and EOF timestamps. The TFE
   composite IRQ establishes image DMA completion.
3. Drain old IRQ readers. A boundary halt stops the master, then checks
   the slave halt acknowledgement. An immediate halt first changes
   the right IPP to internal mode and then explicitly halts each side.
   After a clean halt, `resume` restores the link. Obtain a fresh IRQ
   handle. A stale snapshot is rejected.
4. A bad stripe or receiver failure quiesces the pair. Keep downstream
   buffers mapped. For recovery stop external traffic and dispatch,
   reset both writers and both decoders and re-arm before resuming.
   An independent RDI accompanying dual capture drops the first frame
   with `Route::skip` set to one as in `cam_tfe_csid_enable_rdi_path`.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Format and error handling | T3 | Six properties and seven Kani harnesses covering crops, selectors, packet fields, capture slots and error escalation |
| Control | T2 | Thirteen tests including RAW16 byte order, packet damage, a simulated PHY to RAW10 fan-out, metadata filtering, CPAS fuse gating, dual control, rollover, isolated faults, timeouts and cancellation |
| Paired capture | T2 | Eight scenarios cover overlap, ordered start and stop, mode and crop readback, receiver and stripe failures, timestamp retries, cancellation, recovery and unilateral loss |
| Integration | T2 | Six tests covering `Send`, clean fence and sync audits and removal over 215 individual and 318 paired accesses |

On x86-64 debug over `ZeroMmio` and `NopHal`, configure, start, halt,
path reset, timestamp and stop futures measure 680, 720, 480, 456, 240
and 640 B. The paired configure, start, halt, timestamp and stop futures
measure 752, 792, 552, 280 and 760 B. `qcom_csid_wasm_demo` decodes a
simulated RAW10 packet through RDI and both IPP stripes.
The Criterion target compiles idle IRQ and plan cases. No benchmark
numbers are available.

## Known gaps

No secure sessions, userspace request packets or
overlap processing. Physical frontend selection and routing remain
external. The model accepts either frame payloads or CSI-2
traces after lane merging. The latter exercise header correction, CRC
status and packet capture. The model exposes IPP pixels as little-endian
words. Overflow timing, hardware ECC reporting and lane interactions
require hardware validation.
