# halos-qcom-rotator

Qualcomm SDE R3 standalone image rotation, reflection, decimation and
writeback. The `no_std` host operates on a caller-provided MDSS aperture,
a VBIF aperture and already mapped frame buffers. `halos-qcom-rotator-model`
interprets the register DMA programs and direct register path on `sim`.

## Scope and references

The controller decodes MDSS 3.0, 4.0, 4.1, 5.0, 5.2, 5.3, 5.4, 6.0, 6.3,
6.6 and 6.9 with ROTTOP 1.0 or 1.1. The feature matrix controls inline
stream buffers, UBWC 2–4, partial writes, 3:2 scaling, and hardware or
software timestamps. The full R4 format set has 78 input and 74 output
combinations. Individual products support subsets. RGB, planar and
semiplanar YUV, packed 4:2:2, P010, TP10, Venus, A5X and UBWC addresses
share the same surface validation path. Scaling is isotropic, either 3:2
when supported or factors of two through 64. UBWC output is capped at
four and TP10 at two.

The hardware reference is the Linux Qualcomm display tree under
`techpack/display/rotator`.

| Implementation | Linux reference |
| --- | --- |
| `config.rs`, `regs.rs` | `sde_rotator_base.h`, `sde_rotator_hwio.h`, `sde_rotator_r3_hwio.h`, `sde_hw_rotator_hw_rev_init` |
| `format.rs`, `job.rs` | `sde_rotator_formats.c`, `sde_rotator_util.c`, `sde_rotator_verify_format` and `sde_hw_rotator_validate_entry` |
| `power.rs`, `vbif.rs` | `sde_rotator_core.c`, `sde_rotator_base.c` and `msm/sde/sde_hw_vbif.c` |
| `program.rs` | `sde_rotator_r3.c` fetch and writeback, CDP and LUT setup, timestamp packet and command launch |
| `ctrl.rs`, `queue.rs` | R3 reset, power events, direct and register DMA interrupt and completion paths |
| `security.rs` and `scm::display` | `sde_rotator_secure_session_ctrl`, `sde_smmu_secure_ctrl`, `sde_mdp_map_buffer` and `__qcom_scm_mem_protect_sd_ctrl` |

## Layout and ownership

Use `blit::Image<Format>` with a half-open crop. RGB format names give
the component order from most to least significant bits. `Abgr8888` is
R, G, B, A in increasing byte addresses. `Vyuy` selects the source field
ordering Cr, Y0, Cb, Y1. `Modifier::Venus` follows the 512-byte NV12/NV21
pitch and 512/256-row luma/chroma granularity from
`include/media/msm_media_info.h`. P010 uses a 256-byte pitch multiple.
Use `Format::layout` to allocate packed planes or separate mappings in
register order. For UBWC the metadata is physically before the
corresponding data and occupies slots two and three. For field extraction
the image describes the full alternating-line allocation and the crop
uses field coordinates.

The controller owns one to 64 disjoint 32-bit device mappings. Slot
numbers 0–7 and 8–15 correspond to the high and low queues. Each gets
128 dwords of private command RAM and a monotonically tagged `Ticket`.
Earlier engines also need an independent 64-byte DMA allocation for
solid-fill timestamp packets. There is no caller-supplied command stream.

Use `blit::Engine::buffers` to access idle storage. A job can share a
read-only mapping but holds each write allocation exclusively. Every
active frame, including a frame whose wait was cancelled, must remain
mapped until completion or a successful hardware reset and bus drain.
The controller performs cache transfers for host mappings. The embedding
prevents aliases outside this pool and handles fences between engines.

## Protected video and camera

`Controller::protected` accepts ordinary DMA, device-only
`hw::dma::memory::Protected` leases or a mixed `Allocation` pool. Keep
the protected video IOVAs translated by the secure CP_PIXEL context.
Read and write planes within a job must share the same domain. The
driver sets all four SSPP address bits and the WB enable bit on each
protected operation and clears both before any software timestamp.
The nonsecure bank serves timestamp storage throughout.

`Controller::camera` uses a caller-supplied secure stream ID and
physical SCM descriptor. Protected slots use single physical extents
strictly below 4 GiB assigned to CP_CAMERA_PREVIEW. Grant read and
write permission for a destination. Call `enter_camera` with both
queues idle, the SCM transport and a secure context-bank provider.
Only protected jobs can run during that session. `leave_camera`
returns the route to CP_PIXEL before bank reattachment. Drain failures
can be recovered with `recover` or `stop_camera`. A lost monitor reply
or interrupted bank operation blocks submissions until a successful
return. On removal, independently isolate DMA before `isolated_camera`.
Use `into_camera_buffers` after shutdown to retrieve the image leases,
timestamp buffer and stream descriptor.

## Integrating

1. Build `Config::new` with the transport and granted VBIF client IDs.
   Configure priority remappers, optional request LUTs, CDP, XIN limits
   and DRAM bank policy. A missing LUT preserves the current register
   contents. Only use `always_on` on a dedicated VBIF. Serialize shared
   MDP and VBIF field updates with the parent display owner.
2. Attach with `Controller::new`. Supply a `Resources` provider for
   absolute power, clock and bandwidth grants. It must tolerate retries,
   keep registers accessible across retunes and retain the old floor on
   failed retunes. Call `start` with exclusive handoff of an idle engine.
   `stop` can unwind an interrupted start.
3. For queued work, call `reserve` with a representative job per stream
   while idle. The highest frame rate governs aggregate clock and data
   votes. The caller accounts for all concurrent streams. `submit` checks
   each frame against the grant and occupancy. Direct operation accepts
   one high-priority frame. `run` includes reservation and waiting for
   one isolated offline job.
4. For inline work, grant a cache slice in `Config::slices` and pass an
   `Inline` description. The display owner must establish the matching
   cache and trigger routing, flush the display after submission and
   keep the backing allocation pinned while the display can access it.
   Inline jobs run exclusively on the high-priority register DMA queue.
5. Use `wait` or `poll`, or forward `IrqHandle::take_irq` to `on_irq`.
   Mask delivery until owner dispatch. Inspect every ticket in the
   returned `Batch`. Coalesced completions and a lost delivery edge can
   be recovered from hardware counts or a software timestamp. The older
   inline path uses the descriptor interrupt directly.
6. `recover` aborts both queues, drains both bus clients and restores
   the committed reservation. `stop` releases clocks and restores saved
   VBIF fields. After removal, confirm independent DMA isolation before
   calling `isolated` to release grants. Then use `into_buffers`.

## Verification

| Area | Tier | Evidence |
| --- | --- | --- |
| Symbolic bounds | T3 | Ten Kani proofs cover revisions, cyclic completion arithmetic, slot and client isolation, descriptor masks, compressed scale limits, outstanding requests, ten-bit packing, physical bounds and domain selection |
| Geometry and policy | T2 | Eleven tests including three generated properties cover products, allocation, ratio limits, sampling, register words and load votes |
| Model execution | T2 | Thirty tests cover every source format, both command paths and all eight orientations, pixel and chroma results, stream buffers, dual queue saturation, 12-bit rollover, cancellation, faults, reset, protected overlay and physical preview with real VM assignment |
| Display handoff | T2 | Four tests compare layouts and feed ordinary, protected camera and translated video surfaces to `qcom-sde` on one DMA bus |
| Register audit | T2 | Three tests check fences and cache synchronization, `Send` control futures and removal at every access. Direct, hardware timestamp and software timestamp runs exercise 420, 600 and 730 accesses. Secure camera runs exercise 422, 469 and 537 |

[Protected scanout tests](tests/scanout/protected.rs) exercise physical
VM assignment, independent SMMU-v500 context handoff, and read/write
translations obtained through ECATS. The model snapshots each engine's
permissions for the lifetime of a static mapping and clears that route
before unmap. It checks sampled pixels and denies writes to read-only
video inputs and to the display's mapped surface.

A local differential check compared the source and destination words,
strides, plane sizes and total bytes against the Linux C format tables,
R3 packing expressions and `sde_mdp_get_plane_sizes` for 369,978
representable combinations of format, width and height. All matched.

On x86-64 debug with `NopHal`, `ZeroMmio` and `HostDma`, the start,
reserve, run, wait, recover and stop futures measure 480, 424, 488, 256,
432 and 472 bytes. Camera entry, leave and stop use 344, 344 and 504
bytes. The WASI example `qcom_rotator_wasm_demo` rotates and
mirrors two arrays and receives one combined interrupt. It also runs
a camera job across a secure stream switch. The Criterion
target covers packing, dual-stream votes and plane validation. No
benchmark timings are available.

## Known gaps

The model verifies tiled and compressed DMA footprints without decoding
private tile swizzles or UBWC payloads. Its linear scaler uses nearest
samples and cannot establish hardware filter quality. Actual pixel
filtering, timing, power and cache behavior need silicon verification.
Page grants, physical mappings, context banks, cross-engine synchronization,
clock-tree setup and display routing remain platform responsibilities.
The driver has no userspace ioctl layer, buffer importer or in-place path.
