# halos-qcom-ope

Qualcomm offline image processing engine, revisions 1.0 and 1.1. One
controller owns two disjoint DMA arenas and serializes image jobs
without allocation. Power and bandwidth votes are external to the
engine. A dedicated CDM 2.1 issues batched work and DMI table uploads.

## Implemented

- Identify the shared 1.0 register map, issue separate TOP and fetch
  engine resets, configure interrupt masks and capture processing, bus
  and size violations. The error snapshot includes all 32 PP status
  words on processing violations.
- Construct a complete stripe for the two read masters and eight
  write masters. Support Bayer and YUV metadata, NV12 and NV21 chroma
  swapping, per-plane offsets, strides, widths, horizontal placement,
  alignment, packing and optional master disable.
- Preflight batches of one to sixteen frames with up to 32 stripes
  per frame. For non-real-time work, split up to 48 stripes into
  independently dispatchable groups. Keep global stripe positions
  and reapply frame parameters at arbitration boundaries. The 32-bit
  interrupt subsampling mask limits each group to 32 stripes.
- Inline register writes for each stripe, followed by a composite
  register-update wait. Inter-frame waits disable prefetch. One
  final composite idle wait separates the last stripe from dispatch
  completion. Support ordered double-buffered, single-buffered and
  stripe parameters. PP-only register checks exclude version and
  status words, DMA masters, IRQ control and adjacent blocks.
- Direct single-stripe MMIO for register-only parameters. This path
  requires both fetch and write completion. The CDM path follows
  downstream scheduling and also requires explicit CDM retirement.

Hardware facts come from downstream Linux `techpack/camera/drivers/
cam_ope/ope_hw_mgr/ope_hw`, especially `ope_dev.c`, `ope_hw_100.h`,
`ope_core.c`, `top/ope_top.c`, `bus_rd/ope_bus_rd.c` and
`bus_wr/ope_bus_wr.c`. The request limits and pixel patterns follow
`cam_ope.h` and `cam_defs.h`. Watchdogs use the real-time limit from
`cam_ope_hw_mgr.h` and the two reset limits from the TOP and read
drivers. The read IRQ code monitors both the bits enabled in the
register table and the separate violation mask tested in the ISR.

## Ownership and integration

Map the engine with the embedded dispatcher at relative byte zero.
OPE accesses start at TOP offset 0x400. Provide separate nonoverlapping
input and output arenas, each 64-byte aligned and entirely within the
32-bit DMA aperture. Use storage sample counts for width, including
both chroma components. Express plane offsets and strides in bytes.
The driver treats `x_init` as a packing-group-aligned horizontal
sample position. Disjoint output spans are checked per stripe,
including interline padding. Reserve sufficient storage for the
chosen processing parameters.

1. Establish the CPAS, clock, power and IOMMU resources. Start the
   dispatcher if used, then call `Controller::start`.
2. Supply input via an initialized mapping or `write_input`. Use
   `Frame::new` and `Work::Batch`, or `Frame::group` in order.
   `Work::words` preflights the command buffer. Provision the CDM
   slot for all dwords plus its terminal interrupt.
3. Pass `submit_cdm` a callback that submits the validated stream
   to the dispatcher. Keep the corresponding DMI table uploads
   mapped and immutable. Return a callback error only if the
   dispatcher left the list unpublished.
4. On successful CDM retirement drain the OPE IRQ snapshots, then
   call `finish_cdm`. For direct submissions, use `submit` and
   `wait`. A timeout retains the lease. Copy output with
   `read_output` or synchronize a zero-copy segment via `output`.
   Release only after all downstream access ends.
5. On a dispatcher fault stop or reset it externally and call
   `abort_cdm`. Synchronize IRQ handlers and recover OPE before
   reusing memory. `stop` resets the engine and masks interrupts.
   Keep mappings and clocks valid until both engines are quiet.

The [paired TFE integration](../qcom-tfe/tests/sensor/dual.rs)
loans an entire joined frame through `hw::dma::View`. The TFE and
OPE requesters use different v500 domains with matching image IOVAs.
OPE and its dedicated CDM share a domain. Their command, input and
output mappings cover physical pages above 4 GiB. The simulation
raises fetch and write violations on route denial and tests recovery.

## Protected images

The stage-two path uses the physical windows returned by downstream
`cam_smmu_map_stage2_buffer_and_add_to_list` for the secure camera
context selected in `cam_ope_hw_mgr.c`. Authorize both contiguous image
buffers for camera access, initialize them, then wrap each owner in
`hw::dma::memory::Protected` and pass both to `Controller::secure`.
Attach errors return both handles. Mixed ownership, overlapping ranges
and addresses above the engine aperture are rejected. The caller selects
the external context and maintains the grants for input and output.

Linux `cam_ope_bus_rd_update` programs a common fetch security word.
Direct and CDM submissions set this on every stripe before the read
clients. Both clients share the mode. Ordinary acquisition clears the
word. The write client table lists no independent security control and
the Linux write path programs none. The model checks the captured read
word against an independently declared `map` or `map_protected` grant.

Protected jobs retain the usual fences and retirement rules. CPU staging
and readback require CPU-mappable buffers. Use `protected_view` to lend
the completed output to a device. Stop the recipient before retiring
the job. Quiesce all masters before reclaiming the grants. The
[protected TFE path](../qcom-tfe/tests/sensor/secure.rs) exercises two
camera assignments, a joined image, real CDM command execution and
device-only RAW10 conversion. CPU comparison follows host reclamation.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Geometry and addressing | T3 | Eight Kani harnesses and five properties cover DMA aperture, packing, register direction, PP windows, security selection and sampling |
| Engine control | T2 | Nine scenarios for translation denial, resets, stale IRQs, removal, watchdogs, cancellation and lease lifetime |
| DMA and dispatch | T2 | Four pixel tests and six program tests cover packed and plain conversion, eight write clients, swap, batches, stripe tails, tuning and atomic rejection |
| Protected control | T2 | Three scenarios exercise recovery, both domain mismatches, rejected attach, cancellation, device-only handoff and explicit lease return |
| Integration | T2 | A two-frame CPAS, CDM and OPE scenario exercises DMI and actual DMA, withholding idle to check retirement |
| Audit | T2 | Three tests for `Send`, fence and sync audits, and removal over 186 register accesses |

On x86-64 debug with `NopHal` and `ZeroMmio`, start, wait, recover
and stop futures measure 432, 304, 432 and 432 B. The WASI demo
`qcom_ope_wasm_demo` transfers packed RAW10 into high-aligned
halfwords. Criterion targets compile for IRQ handling and CDM
construction. No throughput measurements are available.

## Known gaps

Hardware operation remains unverified. In particular, confirm
horizontal offset units, transaction alignment, direct completion
signals and interrupt timing on silicon. The model performs real
strided reads and writes and scalar sample conversion. It uses
nearest-neighbor sampling or a caller callback for processing.
Statistics payloads, ISP algorithms and ARGB conversion are synthetic.
The caller supplies documented PP programming and calibration values.
Firmware authorization, external context switching, opaque userspace command lists and kernel
memory handles are outside the API. One hardware job owns the
arenas at a time.
