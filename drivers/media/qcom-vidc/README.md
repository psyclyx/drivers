# halos-qcom-vidc

Qualcomm Venus AR50 Lite video engine, OX firmware ABI. The host is
allocation-free and supports up to sixteen simultaneous sessions,
including up to three protected streams. Each session has separate
input and output queues. One controller instance owns one engine and
one set of firmware queues.

## Coverage

| Interface | Supported |
| --- | --- |
| Decoder | H.264, HEVC and VP9, including thumbnail mode, decode or display order, concealment colors, dual output and sequence-change continuation |
| Encoder | H.264 and HEVC, fixed or adaptive quantizers, eight rate-control modes, GOP, long-term and hierarchical references, slicing, intra refresh, deblocking, timing, video signal, NAL framing, mirror and rotation |
| Raw frames | Wide-stride NV12, encoder NV12 and NV21, P010, NV12 UBWC, TP10 UBWC and encoder RGBA UBWC |
| Dynamic controls | Key frame, bitrate, I/P/B quantizers, mark and use long-term references, EOS and explicit flushes |
| Per-frame data | Typed timestamp, interlace, aspect, crop and MISR, concealment, recovery, user data, timing, pan-scan, stereo, VPx color or VUI, HDR mastering and light, histogram, QP, frame bits, LTR, ROI, HDR10+ and external CVP analysis |
| Protected video | Mixed sessions, CP apertures, class-specific IOVA checks, device-only leases, ordinary metadata and protected VP9 retention |
| Core | Power votes, reset, authenticated boot port, queue setup, optional trace map, UBWC configuration, system-cache grants, suspend and resume, diagnostics, watchdog and shutdown |

The stream limits come from the AR50 Lite capability table. Decoder
dimensions are 96–1920, encoder dimensions are even and 128–1920.
Both directions are bounded by 8,160 macroblocks per frame and 489,600
per second. At 1920×1080 this allows 60 frames per second. Smaller
pictures can run at up to 120. The core limit includes every active
session. Admission also checks clocks, aggregate frame storage in
macroblocks and DRAM bandwidth. Three VP9 sessions are allowed per
engine. A registered session occupies its quota through closure until
unregistration. This also bounds the set that can restart after reset.
The caller and firmware still have to agree on profiles, tools,
pixel layout and metadata.

## Integration

1. Supply a mapped MMIO aperture covering the CPU, wrapper and CPU
   status views in `regs`. Provide `transport::SHARED` bytes of
   contiguous coherent or uncached DMA memory and `SCRATCH_WORDS`
   CPU words. Firmware and host independently update neighboring
   queue-header fields. CPU cache maintenance alone cannot make a
   shared cache line safe. Keep every firmware-visible IOVA nonzero,
   page-aligned and within the 32-bit address space.
2. Construct `Controller<M,D,S,N>` with a `Config` specifying an
   increasing clock table in Hz, a peak interconnect allowance in
   bytes per second and any optional integration properties.
   `S` bounds sessions and `N` bounds slots per port. Their storage
   is embedded in the controller. Set both to realistic capacities,
   particularly on limited stacks. Frames use up to fifty slots in
   flight per port. The surrounding video queue can reserve up to
   sixty-four.
3. Implement `Resources::change` as idempotent absolute grants.
   `start` requests bandwidth, supplies, bridge resets and clocks.
   `Timeouts::bridge` sets the assertion interval for each reset and
   defaults to 400 µs.
   After checking the wrapper it requests authenticated processor
   boot, publishes the queue table and waits for firmware readiness
   and initialization. An optional version response may arrive later.
   The platform owns firmware selection and authentication, the MMU,
   power domains, clocks and resource identifiers. Trace mappings
   and cache IDs must have already been authorized. The test in
   `tests/session/pas.rs` composes the real MDT and Qualcomm PAS host
   with a simulated secure service, including authentication refusal.
4. Allocate three disjoint mappings in `Storage` for the session's
   codec-private memory, client inputs and client outputs. Set
   `contiguous` only if every allocation is physically contiguous.
   `Setup::capacities` and `Setup::metadata_capacities` provide initial
   estimates. Firmware may request more. Register an `Instance` and
   run `Open`, `Configure`, `Load`, then `Start`. Both frame arenas
   have to fit the full advertised count at the negotiated alignment.
   `Memory::plan` computes the same initial layout independently from
   a captured HFI requirements list.
5. Obtain a `SessionView` and reserve frames with `video::Session`.
   `PortPlan::slot` computes a relative lease for a contiguous pool.
   Write a compressed packet or a full raw surface to a staged input.
   If input metadata is configured, provide a terminated record list
   with `write_extra` or `write_extra_with_roi`. A list containing
   only `Content::End` is valid. The full ROI map includes partial
   edge blocks and rows padded to eight 16-bit entries. Use
   `Setup::roi_bytes` to size it. Enable CVP only with firmware support
   and a compatible external analysis producer.
6. Call `enqueue` with either port or both. Private reference buffers
   and destinations are supplied before any input in the same batch.
   A full command ring leaves the reservations staged. Retry after
   firmware progress. Discarded or empty EOS inputs still return a
   lease. Receive all input and output events, check their statuses,
   consume successful frames and release the corresponding tickets.
   Read output metadata before releasing its frame. With `READ_ONLY`
   firmware keeps an independent reference until its release event.
7. The initial vote is the configured peak. `scale` selects a smaller
   vote from registered stream settings and recent compressed packet
   sizes. Call `boost` before adding load or increasing bitrate.
   A clock or bandwidth shortfall rejects admission before publication.
   The estimator rounds bandwidth upward at the final MB/s boundary.
   It does not implement a sampling governor. Choose operating points
   and guard bands for the actual workload.
8. To finish, drain the stream and execute `Stop`, `Release` and `End`.
   Unregister its closed instance. `Controller::stop` shuts down the
   core and releases resource grants. Use `into_buffers` and
   `into_storage` to recover the mappings. Neither method implicitly
   stops DMA. Keep all mappings pinned until a successful shutdown
   or an independent guarantee that DMA access has been revoked.

## Protected sessions

Use `Controller<M,D,S,N,F>` with ordinary coherent queue memory `D`.
For protected-only payloads use `F = video::Protected<L>`. For mixed
sessions use `F = video::Allocation<D,L>` and `Storage::map_frames`.
The default `F = D` preserves an ordinary controller's storage API.
Here `L` is an opaque platform lease. The driver cannot read or write
its contents. A producer or consumer in the same protection domain
must populate and consume the surfaces.

1. Construct `ContextBanks` from the four IOMMU IOVA pools. Bind them
   before registration and power-up. The ordinary pool contains the
   OX region, optional trace addresses, all extra records and all
   unprotected sessions. The three disjoint CP pools lie entirely below
   that pool. A cold boot issues `Step::Protect` after authenticated
   processor boot and before initializing the shared queue directory.
   Handle that step with `scm::memory::Video::protect`. Fail it if the
   secure monitor is unavailable. Resume preserves the installation.
2. Assign pages to the VMID given by `Class::vmid` and map each range
   in the corresponding context. Pass five device-only leases and one
   ordinary metadata mapping to `Instance::protected`. Keep assignment
   state available for cleanup on any construction error. For example
   use a reference as the lease. `Controller::register_slot` leaves the
   instance with its caller if registration fails. Address checks alone
   cannot verify page ownership, physical aliases or MMU state.
3. Supply `Workspace` to `Memory::plan` for independent sizing.
   `Memory::used` and `persistent` refer to the ordinary arena.
   `protected_used` reports the three private CP footprints. Keep both
   the protected image and ordinary extra planes mapped for retained
   VP9 pools. Late returns release both together.
4. Quiesce the session and firmware before extracting leases with
   `into_parts`. Unmap the IOVAs and return the backing pages to their
   original owners only once all relevant engines have stopped DMA.

| Class | Decode | Encode |
| --- | --- | --- |
| CP_BITSTREAM | Input, scratch, persist | Output, scratch |
| CP_PIXEL | Both outputs including reference pictures, scratch2 | Input, scratch2 |
| CP_NON_PIXEL | Scratch1, persist1 | Scratch1, persist, persist1 |
| Ordinary | Interface and output metadata | Interface and output metadata |

Secure encoders use a single input plane, Annex B framing and at most
35 Mbit/s. The image quality mode is unavailable. The selected secure
contexts have no reconstructed-picture mapping, so a nonempty
`Buffer::Recon` requirement fails negotiation. `tests/session/security.rs`
shows the real PAS and SCM calls, five secure page assignments,
translated device IOVAs, protected decoding and reclamation on a
simulated bus. It also exercises concurrent protected encoding and
ordinary decoding across a power collapse.

## Concurrency and recovery

One serialized owner drives all sessions. An IRQ worker may keep a
cloned `IrqHandle`, acknowledge a source and pass its snapshot to
`on_irq`. Drain responses with `drain` until empty. `poll` combines
acknowledgement with checking the queue. The independent debug ring
has no interrupt and is read with `debug`. The failure-reason page
remains readable after a watchdog.

Each session allows one response-bearing operation at a time.
`issue` returns immediately with its token. `wait_for` and `execute`
deliver unrelated notices to the supplied sink, including completions
for other sessions. Their cancellation leaves the operation outstanding.
Recover its token through `Instance::pending`. A command timeout,
malformed lease, watchdog, corrupt ring or system fault requires a
core stop. An empty `wait_next` timeout leaves all leases in place.
Session rejection can be isolated with `Abort`. A cancelled core power
transition requires `stop`. The provider must handle cleanup even if
the previous step applied partially. In particular, successful
`Firmware::Shutdown` must guarantee quiescence. Retry a failed
shutdown with the original provider and mappings.

A decoder waits for `SESSION_CONTINUE` after a sequence event, even if
firmware reports sufficient buffers. As in
[handle_event_change](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/video/msm/vidc/msm_vidc_common.c#L1626-L1693),
a change to coded dimensions, component depth class, progressive-only
status or HEVC BT.2020 membership reconfigures the output port. Reports
can omit picture structure or color. The driver retains the last signaled
values. It also checks reference counts, firmware requirements and votes.

For unchanged settings `drain` sends a single continuation automatically.
References, buffer registrations and client leases remain intact. A
pending command or pause defers continuation until its completion or
resume. If the command ring is full the notice still reaches the owner.
`Phase::Prepared` then requires a `continue_stream` retry after firmware
makes space. The retry publishes no additional buffer descriptors.

When the session enters `Changed`, flush the output queue, release all old client destinations,
call `adapt`, issue `Refresh`, update votes and call `continue_stream`.
A paused session first resumes to expose its pending change. Persistent
firmware regions must remain in place. Split-output VP9 may retain
references through the flush. The allocator skips up to eight retired
pools until their individual late returns. Insufficient storage requires
abort and a new session with larger mappings.

## Layout and Linux references

The vendor Linux tree under `techpack/video/msm/vidc` documents the host
protocol. `hfi_ar50_lt.c` supplies register offsets, reset, interrupt and
power-collapse sequences. `hfi_common.h` and `hfi_common.c` describe
the queue directory and wrap protocol. `hfi_packetization.c`,
`hfi_response_handler.c`, `vidc_hfi.h` and `vidc_hfi_helper.h` describe
the ABI implemented in `spec/vidc-hfi`. `msm_vdec.c`, `msm_venc.c`,
`msm_vidc.c`, `msm_vidc_common.c`, `msm_vidc_platform.c` and
`msm_vidc_buffer_calculations.c` describe properties, sessions,
buffer counts, references and frame sizes. AR50 Lite obtains its
private buffer requirements from firmware. `msm_smem.c` defines CP
classes and the encoder bank remapping. `hfi_common.c` describes
`__protect_cp_mem` and its boot ordering. `msm_vidc_clocks.c` and
`msm_vidc_bus_ar50lite.c` supply performance terms. The UAPI headers
`msm_vidc_utils.h` and `msm_media_info.h` describe metadata and the
`spec/venus` surface geometry. Frame leasing uses `subsys/video`.

The controller, resource and interrupt paths are in `ctrl`, `boot`,
`power` and `irq`. `transport` publishes complete batches and reads the
response and debug queues. `params`, `encoder` and `metadata` validate
configuration and assemble property values. `security`, `memory` and
`retained` partition DMA regions. `session`, `submit` and `finish` own per-context
state, firmware operations and frame returns.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Boot, power and IRQ | T3 | Command traces, real PAS integration, fault injection, cancellation and shutdown retry |
| HFI and video | T3 | All three rings wrap, producer backpressure, interleaved sessions, late VP9 returns, continued and reconfigured streams, crossed pause or stop, and corrupt completions |
| DMA and removal | T3 | Clean fence and sync audits, bounded sweeps over 121 ordinary decode and 80 protected encode accesses |
| Protection | T3 | Secure grants, PAS and CP setup, mixed sessions, class mismatch, retained VP9 mappings and cancellation |
| Settings and planning | T3 | Golden property words, geometry, votes, QP, address limits, generated allocations and nineteen Kani harnesses |

Eighty-six native tests include seven generated properties. The
`qcom_vidc_wasm_demo` WASI example runs a split-output frame in each
protection mode through the same register path. The eight measured control futures are `Send`.
On the host test types they occupy 400, 344, 344, 352, 240, 360, 392
and 392 bytes. The Criterion target covers property encoding, private
memory planning and combined load estimates. No benchmarks were run.

## Known gaps

The model is an independent OX peer with scripted frame results.
It validates the host contract and DMA traffic. It does not execute a
proprietary image or implement elementary-stream codecs. No silicon or
real firmware has been tested. HEIC grid assembly,
other VPU revisions, arbitrary memory imports, stereoscopic multiview
decoding and platform-specific firmware, clock, MMU and crash recovery
services remain outside this driver.
