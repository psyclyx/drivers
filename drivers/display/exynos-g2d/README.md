# halos-exynos-g2d

Samsung G2D standalone composition, color conversion, polyphase scaling,
rotation and DMA writeback. This `no_std` driver owns the job manager and
builds bounded little-endian command lists. An independent `sim` device
interprets each list and renders uncompressed SDR frames.

## Profiles and references

| Generation | Source banks | Block compression | HDR |
| --- | --- | --- | --- |
| GS101 | Four | AFBC v1.2 and lossless SBWC | Legacy |
| GS201 | Four | Adds lossy SBWC | Legacy |
| Zuma | Four plus a bottom fill, shifted register banks | Both | v2.2 |

Register and field references come from Samsung's Linux `exynos/g2d`
driver. The crate is GPL-2.0-only. The default throughput profile is
derived from `g2d_drv.c`. The filter taps in `halos-exynos-color` retain
Samsung's license and provenance.

| Implementation | Linux reference |
| --- | --- |
| `config.rs`, `regs.rs` | `g2d_drv.c`, `g2d_regs.h`, `g2d_task.h` |
| `format.rs`, `job.rs` | `g2d_format.h`, `g2d_uapi_process.c`, `g2d_validate_image_format` |
| `program.rs` | `g2d_import_commands`, `g2d_prepare_layer`, `g2d_complete_commands` in `g2d_command.c` |
| `power.rs` | `g2d_perf.c` and `g2d_drv.c` |
| `security.rs` | `g2d_secure.h`, `g2d_regs.c:g2d_hw_push_task` and `g2d_task.c:g2d_execute_task` |
| `queue.rs`, `ctrl.rs` | `g2d_regs.c`, `g2d_task.c` and the job interrupt and timeout paths |

The Android graphics interface supplies the register fields normally
prepared above the kernel. See the [compositor](https://android.googlesource.com/platform/hardware/google/graphics/common/+/562ede8d98ea101c3ccbac20a587a673261acfc3/libacryl/acrylic_g2d.cpp) and
[register indices](https://android.googlesource.com/platform/hardware/google/graphics/common/+/562ede8d98ea101c3ccbac20a587a673261acfc3/libacryl/local_include/uapi/g2d.h) for CSC, scaling, blend, plane flags
and resource requests. The [Zuma capabilities](https://android.googlesource.com/platform/hardware/google/graphics/zuma/+/d2b6028219b013ba45edd2e6bab77a967749dd59/libcap/acrylic_capability.h) and
[Zuma](https://android.googlesource.com/platform/hardware/google/graphics/zuma/+/d2b6028219b013ba45edd2e6bab77a967749dd59/libacryl_plugins/libacryl_hdr_plugin.cpp), [GS101](https://android.googlesource.com/platform/hardware/google/graphics/gs101/+/da05cbde329a520defb14a6e19d2e0fd011cae21/libacryl_plugins/libacryl_hdr_plugin.cpp) and [GS201](https://android.googlesource.com/platform/hardware/google/graphics/gs201/+/bd329a3d9a55c3a5dfaa871e23c24f242a7399a5/libacryl_plugins/libacryl_hdr_plugin.cpp)
HDR implementations define bank selection, curve sizes and field widths.

## Images

- Image dimensions range from 1 to 8192. Crops are half-open. Respect
  chroma sampling and compression alignment in `Format::layout`. RGB
  names follow register order with the high bits first. An `Abgr8888`
  image contains R, G, B and A in increasing byte addresses.
- The 22 linear catalog entries include RGB, planar 4:2:0 and semiplanar
  4:2:0 or 4:2:2 with eight-bit or high-justified ten-bit components.
  `Modifier::Mfc` locates NV12 chroma after a luma allocation padded to
  64 columns and 16 rows. Supply the stored width as the image width
  and crop to the visible rectangle. `UOrder` supports tiled RGB output.
- `Format::scanout` describes 18 common linear layouts. The display
  controller separately validates format and size. Pass the same matrix
  and range in the display layer. Ensure writeback and display bindings
  agree on all layout details before sharing a mapping.
- AFBC v1.2 uses 16×16 or 32×8 superblocks, 128-byte alignment and one
  allocation. A source uses its last pixel index for width and height
  and the same pointer for header and payload registers. A destination
  uses actual dimensions and distinct header and payload pointers.
  [halos-afbc](../../../spec/afbc) computes the shared allocation size.
  For a display handoff after writeback, `Format::afbc_scanout`
  supplies the complete image mapping and matching DPP block selector.
  Validate both with the display channel and use the same color matrix
  and range. Only the producing engine can vouch for body offsets.
- Lossless SBWC order is luma payload, luma header, chroma payload,
  chroma header. Use `Format::sbwc_storage` for two mappings with each
  header following its payload. Lossy mode uses only slots zero and two.
  For eight-bit 4:2:0, 32-pixel-aligned widths and 16-row-aligned
  heights give matching codec and display component sizes. Ten-bit G2D
  uses 160 bytes per 32×4 block. MFC's 192-byte version is incompatible.
- The first layer must cover the writeback crop. SBWC writeback and
  five-layer jobs require a bottom solid fill. `Layer::image` accepts
  all eight combinations of rotation and reflection, fractional phase,
  up to 4× reduction or 8× expansion per axis, global and per-pixel
  alpha, premultiplied and coverage blending and optional HDR curves.
  YCbCr matrices cover BT.601, BT.709, BT.2020 and DCI-P3.
- `Job::geometry` validates every layer and assigns filter, matrix
  and HDR banks. `Job::commands` also checks the register-pair budget.
  Each list has room for 2048 pairs, including the final eight-pair
  alignment. A demanding multi-layer transform can exceed that limit
  even when the individual surfaces fit.

[`halos-sbwc`](../../../spec/sbwc) supplies the shared 32 by 4 block
geometry. G2D lossless ten-bit storage uses 160 bytes per block and
rounds chroma rows independently. Compare trailer offsets as well as
strides when sharing a surface with a codec or camera.

## Integration and ownership

1. Supply an exclusive MMIO window and one to 64 disjoint 32-bit image
   DMA mappings to `Controller::new`. Provision one to 16 queue slots.
   Use one separate 64-byte-aligned DMA allocation of `regs::BYTES`
   (16 KiB) per slot. The caller owns physical allocation, IOMMU
   mapping, resource bindings and cross-engine fences.
2. `start` takes an absolute idle vote, validates the optional revision,
   waits for inherited jobs when requested and resets the hardware.
   `Resources::set` must tolerate retries and keep the previous grant
   until a change succeeds. Use `Vote::select` with integration-specific
   operating points. `stop` can unwind an interrupted start.
3. While idle call `reserve` with one representative job per stream.
   The checked sum covers clock, read and write demand. The caller
   controls the number and frame rate of concurrent streams. Each
   `submit` checks the job against the vote and available mappings.
   `run` combines reservation, submission and a bounded wait for one
   offline frame. CPU access goes through `blit::Engine::buffers`.
4. Read-only sources can be shared across slots. Outputs are exclusive.
   The job description and coefficient references can be discarded
   after submission. The controller synchronizes command and image DMA
   and tracks each slot with a generation-tagged `blit::Ticket`. Keep
   all memory pinned through completion, even after a cancelled wait.
5. Use `poll` or `wait` or forward `IrqHandle::take_irq` to `on_irq`.
   Mask delivery until dispatch to the owner. Inspect all tickets in
   the returned `Batch`. The owner reads fresh completion IDs and error
   state before acknowledging them, so a stale notification cannot
   consume a later ticket.
6. `recover` aborts all jobs and restores the committed reservation.
   `stop` resets and drains before releasing votes. If an access reports
   removal, independently isolate DMA before calling `isolated`. Only
   then dismantle with `into_buffers`.

## Clock and traffic integration

`Performance` implements `Resources` with a `clock::Provider`
for the gate and internal throughput floor plus an
`interconnect::Path` carrying directional traffic. Provide distinct
clock identifiers and a table of supported core Hz to internal kHz.
`Point::from_khz` accepts both values in kHz. Active jobs require a
covering point. Idle retains the gate and releases traffic and the
internal floor. Shutdown closes the gate before withdrawing remaining
votes. Keep the backing power domain available through gate release.

An interrupted request can leave different providers at different
steps of the update. Restore any pending provider transactions first,
then call `recover` to restore the committed reservation on a live
engine. Retry `stop` for an interrupted shutdown. The integration in
`tests/device/performance.rs` binds the real CMU gate, ACPM DVFS
controller and shared BTS vote to a running job.

## Self-protection

Use `Controller::protected` with an exclusive `smccc::Monitor`
when the engine requires secure-world entry. Commands use ordinary
DMA. Image storage can be `hw::dma::memory::Protected` leases or
`Allocation` for a mixed pool. The video aliases with checked
32-bit windows are also accepted. The allocator supplies initialized,
coherent storage and keeps the relevant IOMMU mappings valid.
When the caller needs to retain an allocator key across constructor
errors, use `Protected::new(&mut lease, window)`. The exclusive
borrow lasts for the lifetime of the returned owner.

The controller derives every layer bit from actual image ownership.
All planes in one layer must agree. A protected source requires a
protected destination. Bit 24 controls writeback and the low source
bits follow the hardware bank numbering. The driver writes the mask
to the slot's `JOB_LAYER_SECURE` before publishing the job, even for
an ordinary image on a protected controller.

The first active slot requests engine 37 with `SMC_PROTECTION_SET`.
Overlapping slots share the grant until the last completion or an
acknowledged reset. Failed release retains the affected tickets and
power vote. Retry with `recover` or `stop`. After removal or a lost
monitor acknowledgement, independently isolate DMA before `isolated`.
A successful release or independent platform recovery is required
before reusing images obtained from `into_parts`.

The integration test in `tests/protected.rs` lends seven allocations
through `gs-secure-buffer`. Protected MFC writes an NV12 surface.
G2D combines that same surface with a solid layer into protected RGB
and DPP reads the result with its protected master enabled. The test
checks decoded plane offsets, layer bits, sampled scanout pixels and
reclamation. Private codec windows use translated IOVAs. Both image
windows use identity mappings on the shared simulation bus.

## Verification

| Area | Tier | Coverage |
| --- | --- | --- |
| Symbolic | T3 | Eleven Kani proofs cover layer and slot partitioning, command bounds and addresses, pixel fields, transforms, scale, SBWC extents, performance arithmetic and secure output enforcement |
| Geometry | T2 | 17 tests including four generated properties exercise allocation, validation, rounded ratios, HDR, layer limits and vote calculations |
| Device | T2 | 45 tests exercise every linear format, all orientations, pixel and chroma results, filter banks and HDR command lists, compression addresses, 16 pending jobs, priority, coalescing, stale events, interruption, live gate and bandwidth votes, mixed image domains, monitor faults, recovery and shutdown |
| Display and codec | T2 | Seven tests check protected codec-to-scanout handoff, writeback pixels through a live DPP on the same DMA bus, common linear and AFBC layouts, MFC padding, SBWC register order and incompatible ten-bit allocations |
| MMIO | T2 | Three tests check fences and synchronization, `Send` futures and removal at each of 182 ordinary and 193 protected accesses |

A local differential check exercised `g2d_find_format` and
`g2d_get_payload` in the Linux C implementation on 1,086,554 accepted
format, direction and size combinations. 968,340 byte counts matched.
The remaining cases reflect four explicit differences.

| Cases | Allocation rule |
| --- | --- |
| 41,626 | Count the last partial AFBC superblock when the minus-one source dimension is itself block-aligned |
| 7,456 | Round up partial 64-pixel SBWC header groups before 16-byte stride alignment, matching MFC and DPP |
| 2,464 | Honor the actual 16-byte chroma base alignment of `g2d_set_image_buffer` for planar images |
| 66,668 | Use the true 4:2:2 component depths and sampling even when the C `IS_YUV420P` bit test also matches the 4:2:2 index |

All six programmed reduction kernels matched the Android coefficients
in both dimensions. The interpolation kernel uses reset state. Its
reference model uses the shared Samsung CAL bank, which differs by
one in one coefficient from the Android table.

Measured on x86-64 debug with `NopHal`, `ZeroMmio` and `HostDma`, the
start, reserve, run, wait, recover, stop and isolated futures use 368,
328, 392, 256, 320, 328 and 208 bytes. Protected run, stop and isolated
measure 392, 328 and 208 bytes with a scripted monitor. Performance
replacement and run with the clock and traffic peers use 296 and 464
bytes. The WASI example
`exynos_g2d_wasm_demo` submits two jobs sharing a sprite, checks both
composed images, retires both lists on one interrupt and exercises
a protected job. Criterion
targets cover layout, composition geometry, list size and voting.
Benchmark timings are unavailable.

## Known gaps

The model checks register lists, addresses and DMA footprints for
AFBC, SBWC, U-order and HDR jobs without decoding compressed pixels or
evaluating transfer curves. Uncompressed pixel tests do not establish
bit-exact hardware rounding or interpolation. Physical timing, QoS,
cache effects and integration-specific masks require silicon validation.
The protected path requires self-protecting hardware. Legacy
secure-world command submission, hardware frame-capture repeater
routing, userspace buffer import, firmware and platform clock-tree or
IOMMU setup remain outside this crate.
