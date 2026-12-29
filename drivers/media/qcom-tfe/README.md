# halos-qcom-tfe

Qualcomm Titan Front End 530 camera capture and write bus.

## Scope and Linux files covered

`cam_tfe530.h` defines the register windows, input IRQ masks, write
masters, composite groups and image processing control ranges.
`cam_tfe_core.c` supplies global reset, CAMIF and RDI timing, dual
synchronization, diagnostics, top IRQ handling and register updates.
`cam_tfe_bus.c` supplies port and packer selection, line and frame modes,
DMA geometry, HFR updates, group interrupts and last-consumed addresses.
`cam_tfe_hw_mgr.c` and `cam_tfe.h` describe peer selectors, stripe
geometry and command ordering. Mainline `camss-vfe.c` and `camss-vfe-480.c` supply the two-address
queue discipline and default frame and interrupt masks.

## Layout and ownership

`wire` checks hardware fields, sample packing, 64-bit RDI bus widths,
strides, slices, group timing and the full DMA arena. `regs` describes
the frontend relative to the common camera mapping. The preceding
decoder registers are outside this driver's map. `ctrl` resets and
programs static input and write bus controls. `frame` manages buffer
leases and emits direct or CDM register updates. `irq` acknowledges
both IRQ tiers, samples consumed addresses and retires coalesced
buffers in order. `tuning` restricts supplied register writes to ten
image processing and statistics ranges.

| Write master | Output | Composite group |
| --- | --- | --- |
| 0 | Bayer full | 0 |
| 1 | Ideal raw | 1 |
| 2, 3 | Tintless grid and histogram | 2 |
| 4, 5 | AWB and exposure grids | 3 |
| 6 | Autofocus statistics | 4 |
| 7, 8 | RDI0 and RDI1 | 5, 6 |
| 9 | RDI2 or CAMIF PDAF | 7 |

One owner controls all write masters and the arena. An input submission
includes every configured output on that input. Two buffers can be in
flight per write master. Completed frames can remain leased in other
arena slots. The reported address lacks its lower 12 bits, so every slot
is a multiple of 4 KiB and is recognized by what is left. The same
hardware address is reused only after the owner releases its frame. A
coalesced completion retires older pending buffers of that write master
through the reported address.

## Integrating

1. Supply external clocks, bandwidth, power and an MMIO mapping beginning
   at the shared decoder base. Create `Config::new(slots)` with two to
   eight slots and add each `Stream` with `output`. Set `camif` for pixel
   and statistics paths. Configure the decoder output to match each RDI
   stream. The driver passes RDI packets through a 64-bit write master.
   The pixel path can pack RAW8, RAW10 or RAW12 or emit MSB-aligned
   plain16 samples for 10- and 12-bit inputs.
2. Allocate `config.layout()?.bytes` in one 32-bit DMA range aligned to
   64 bytes. Map the entire range. Set maximum statistics and frame
   payload sizes from the sensor and processing programs. The driver
   checks programmed capacities. Bound upstream traffic accordingly.
3. Call `start`, apply external coefficients with `tune` as needed, queue
   buffers with `submit`, then start source traffic. `submit_cdm` accepts
   per-frame processing parameters and a callback for command dispatch.
   An error from the callback must guarantee nothing was published. A
   dispatcher ticket only confirms execution of the register list.
4. Feed `irq_handle().take_irq()` snapshots to `on_irq` once in order,
   or poll exclusively with `poll` and `wait`. A dual pixel slave uses
   `on_master_irq` with the master's snapshot after checking its own
   error status. Both peers require matching groups and frame cadence.
   HFR masks may coalesce a pair of captures. Queue enough buffers to
   reach a notification frame.
5. `pending` identifies outstanding planes. Use `read` or `plane` after
   completion. End external references before `release`. Read only data
   produced by hardware, excluding uninitialized padding or unused
   capacity. Use `metrics` for counters and blanking diagnostics.
6. Stop input traffic, drain external command dispatch and IRQ handlers,
   then `stop` or `recover`. A successful reset invalidates every frame.
   Retain all mappings on timeout until successful recovery or platform
   isolation. Retrieve the stopped arena with `into_buffers`.

## Paired writeback

The `dual` module accepts two dedicated CAMIF frontends with the same
timing, ports, frame count and sampling schedule. It owns one mapped
DMA arena visible to both. Pair it with [two CSID paths](../qcom-csid).
The caller selects two distinct hardware indices, supplies the
per-side pixel phase and programs any input overlap handling.

1. Create two `Config` values with the local output widths. Set the
   left `Stream::stripe` to zero and the right one to the left width
   in samples. Both must have the same format, height, stride and
   slice height. Size each statistics client independently.
2. `dual::Config::new` programs reciprocal synchronization selectors.
   Use `layout()?.bytes()` to allocate the complete arena. Each image
   has a common base and stride. Its write masters receive complementary
   X initial positions. Statistics go to distinct aligned allocations.
3. Start the secondary, then the primary through `dual::Controller::start`.
   Both verify core, composite group and write bus mask readback. Use
   direct `submit` or `submit_cdm` with two camera-relative bases and
   two sets of tuning words. Both paths arm the secondary first.
   A dispatcher must return an error only before publishing the list.
   CDM completion establishes dispatch status only.
4. Serialize both IRQs to a single paired handle. The primary owns
   composite-done interrupts. A snapshot captures local errors on both
   sides and samples both last-consumed registers for each signaled
   group. The frame can retire only if both report the same leased slot.
   Use `pending` for partial completion. A peer failure or disagreement
   blocks both sides. An interrupted stop retains the common slots until
   both resets succeed. Drain handles before stop or recovery.
5. `plane` synchronizes a segment and `view` lends a completed DMA
   range to a downstream owner such as [OPE](../qcom-ope). Both the
   single and paired owners support this loan without CPU copying.
   Either side selects the same completed image, while statistics are
   selected per side. End all downstream accesses before dropping a
   view or releasing the frame. Stop producers and external dispatch
   before a reset. After removal isolate both masters before unmapping.

## Protected capture

Use `Config::secure_layout` or `dual::Config::secure_layout` for the
stage-two camera path described by `cam_tfe_bus_can_be_secure`,
`cam_tfe_bus_acquire_tfe_out` and
`cam_smmu_map_stage2_buffer_and_add_to_list`. All enabled Full, RawDump
and RDI outputs must use the same protection mode. PDAF shares writer 9
with RDI2 but always uses ordinary memory, as do all five statistics
ports. Enable those ports only if policy explicitly allows the metadata.

1. Reserve contiguous initialized physical camera pages covering
   `protected_bytes()`. Obtain and verify the assignment before
   constructing `hw::dma::memory::Protected`. The caller supplies actual
   permissions, external domain selection and isolation. Wrap the lease
   in `arena::Secure::new`. If `mapped_bytes()` is nonzero, add a
   separate CPU-managed buffer with `with_metadata`. Use disjoint 64-byte
   aligned windows, each with a 32-bit visible extent. The paired layout
   reports both sizes through its `left` member.
2. Call `Controller::secure` or `dual::Controller::secure`. An attach
   error returns both allocations. Each ring uses its own
   `stride(port)` between slots. Queue and retire frames normally.
   Image planes have no CPU sync or readback path. `protected_view`
   borrows a completed image as downstream device-only input.
   `read` and `view` remain available for ordinary metadata only.
3. Drain downstream use, stop all masters, revoke access and reclaim
   the lease before touching its pages. A timeout, ambiguous completion
   or failed stop requires successful reset or external isolation first.

[Protection tests](tests/protected.rs) combine SCM lane selection, D-PHY
RAW10 packets, CSID filters, a physical assignment to the camera VM via
[qcom-secure-buffer](../../security/qcom-secure-buffer), and separate
metadata. The model checks the selected domain independently on each
writer and rejects stale routing. Only after memory returns to the host
does the test compare image bytes. Paired capture checks two sets of
statistics, partial completion and both stripes of the returned image.
The [protected OPE test](tests/sensor/secure.rs) assigns two separate
camera grants, lends a completed paired RAW10 frame to the offline
processor, retires its CDM job and checks that the CPU touches no
image data until both devices have stopped and the loans return.

## 32-bit DMA with high physical pages

The [paired capture](tests/sensor/dual.rs) uses a [v500 page table
fixture](tests/sensor/translation.rs) and four synthetic streams. It
installs `iommu::lease::Lease` mappings for three independent contexts.
The capture CDM fetches read-only command lists. Both writers use one
TFE domain. OPE and its own CDM share the third context. The image
IOVA and physical offsets match in the TFE and OPE tables. That makes
the TFE `view` usable directly by the OPE controller. For different
IOVAs callers must rebase the view to a verified downstream mapping.

The simulation checks each page against v500 ECATS before routing DMA.
At each frame boundary it installs the active master's access rights
on the common image bus. TFE can only write the image. OPE reads the
completed image and writes a disjoint destination. Write-only is a
bus policy on page formats where writable also implies readable. The
two CDMs use separate read-only routes. Both command lists and all
data live above 4 GiB. The test stops all four masters and blocks
the routes before withdrawing mappings and releasing context banks.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire and bounds | T3 | Nine properties and fourteen Kani harnesses cover DMA sizing, group assignment, sampling, events, epoch timing, synchronization and IQ register isolation |
| Control and capture | T2 | Nine scenarios cover translation denial, group completion, double buffering, HFR, stripe sync, PDAF conflicts, malformed inputs, cancellation and recovery |
| Paired writeback | T2 | Thirteen cases cover split packing, statistics placement, peer validation, mixed cadence, coalesced slots, cancellation, reset, removal and error isolation |
| Protected capture | T2 | Seven scenarios cover mixed output classes, two-slot and paired operation, rejected grants, stale routing, invalid consumed addresses and a protected OPE job |
| Pipeline | T2 | Two captures cover TPG → CSID → TFE with CDM and CCI → sensor → PHY → PPI → CSID → TFE with D-PHY header correction, cropped pixels and synchronized packed RAW10 DMA. The uncropped decoder CID and final line trigger a single CCI group-hold batch for the next exposure. The same burst also traverses two CSIDs and two TFEs using one paired CDM batch. A second CDM dispatches OPE to unpack the joined image with no CPU frame copies |
| Integration | T2 | Six tests check `Send`, fence and cache audits and removal across 356 single and 752 paired accesses |

On x86-64 debug with `NopHal`, `ZeroMmio` and `HostDma` the start, frame
wait, recover and stop futures use 432, 304, 432 and 464 B. The paired
versions use 544, 304, 584 and 512 B. The `qcom_tfe_wasm_demo` example
checks DMA stride and shared pixel output. The Criterion target
compiles a frame publish, retirement and release cycle. No timings.

## Known gaps

The model implements register latching, queued addresses, line and frame
DMA, pixel packing, coordinated shadow updates, composite IRQs and
fault injection. It consumes supplied
statistics and PDAF data and does not emulate image processing algorithms.
The caller supplies trusted coefficients, sensor-specific PDAF crop and
skip words, capture limits, external event routing and bandwidth votes.
Platform protection policy, power transitions and tuning LUT generation
stay outside this crate. Pixel stripe units, HFR phase, cross-frontend
timing and physical throughput require hardware validation.
