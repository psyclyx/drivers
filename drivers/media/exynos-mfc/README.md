# halos-exynos-mfc

Samsung Multi-Format Codec 16.6. A no-std host with direct commands for
ordinary and protected sessions, normal-world NAL queues and optional
streaming and system-cache routes. The code works on one independently mapped
core. All storage comes from the embedding.

## Coverage

| Interface | Supported |
| --- | --- |
| Decode | AVC, AVC MVC, HEVC, H.263, MPEG-2, MPEG-4, FIMV1–4, VC-1 and RCV, VP8, VP9, AV1, BPG |
| Encode | AVC, HEVC, H.263, MPEG-4, VP8, VP9, BPG |
| Raw formats | NV12/21/16/61, YUV/YVU 420, P010/P210 in either chroma order, split 8+2 in 420/422 and either chroma order, six RGB packings, SBWC and four lossy SBWC ratios |
| Decoder controls | Display delay and order, IDR, serialization, CRC, frame packing, full SEI, dither, MPEG-4 post-filter, black bars, slice interface, FIMV1 dimensions |
| Encoder controls | Codec profiles and tools, slice limits, reference counts, GOP, temporal layers, quantizers, bitrate, motion search, skip and refresh, weighted prediction, padding, RGB conversion, color, static HDR |
| Picture controls | Force picture type, IDR, dynamic GOP, rate and bitrate, quantizers, temporal layers, long-term references, ROI, delta timestamps, minimum bits, HDR10+ |
| Reports | Frame addresses, visible rectangle, CRCs, reordering, consumed bytes, DPB holds, HEVC output, VP9 color, H.264 temporal layer, static HDR, single-window HDR10+, raw SEI, AV1 grain fields, black bars and queued cycle counts |

Supply an explicit feature mask and, if needed, build-date floors for
individual features. A successful SYS_INIT verifies the expected IP
version. The host rechecks instance settings at OPEN_INSTANCE. Linux
encoder tuning data is optional. `Tuning::check` limits the destination
registers and rejects duplicates. Actual firmware and hardware features
determine the usable subset of formats and controls.

Register definitions and sequencing follow Linux
`media/platform/exynos/mfc` in the Google SoC modules. The main references
are `mfc_regs.h`, `mfc_data_struct.h`, `mfc_core_hw_reg_api.c` and its
header, `mfc_core_reg_api.c`, `mfc_core_run.c`, `mfc_core_cmd.c`,
`mfc_core_isr.c`, `mfc_core_nal_q.c`, `mfc_core_enc_param.c`,
`mfc_core_qos.c`, `mfc_core_qos.h`, `mfc_qos.c`, `mfc.c`,
`mfc_core_otf.c`, `mfc_slc.c`, `mfc_buf.c`, `mfc_macros.h`, `mfc_utils.c`
and `videodev2_exynos_media.h`.

## Decoder negotiation

Use `Instance::with_sbwc_limits` before registration if the integration
defines `sbwc_dec_max_width`, `sbwc_dec_max_height` or `sbwc_dec_hdr10_off`.
The default accepts the firmware decision. Limits apply to coded dimensions
before cropping. With `Features::COLOR_DEC` the HDR exclusion uses the
ten-bit sequence's signaled color description, including both BT.2020
matrix variants and the three transfer functions in Linux
[IS_HDR10](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/media/platform/exynos/mfc/mfc_common.h#L256-L260).
No color description means only the size limits apply.

At [sequence completion](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/media/platform/exynos/mfc/mfc_core_isr.c#L1595-L1633)
the driver checks these limits and records interlaced or AVC MBAFF
streams for direct execution before the first frame. If `Sequence::compressed`
is false, choose a linear `Format` for `Request::Init`. A rejected SBWC
choice leaves the sequence in `Parsed`. As in `mfc_dec_calc_dpb_size`,
obsolete plane minima for an excluded compressed layout do not carry
over to the linear allocation. Inter-frame resizing keeps format
selection fixed. If the new size precludes the registered format,
`reconfigure` returns `Invalid::Format` with the frame pair still staged.
Close and reopen to negotiate a different format.

## Ownership and operation

1. Provide clocks, power, interconnect votes, a live MMIO view and
   disjoint DMA mappings. Keep them available across asynchronous waits.
   Place the core firmware mapping at a nonzero, 4 KiB aligned address
   and the system context above it. Use `wire::FIRMWARE_BYTES` (1 MiB)
   and `wire::SYSTEM_BYTES` (32 KiB) as minima. Optional NAL rings need
   `nal::BUFFER` bytes each, 512-byte alignment, including one extra
   entry after the 128 addressable records. All IOVAs must fit in 32 bits.
2. Construct `Controller<M, D, S, N>` for up to 32 software contexts and
   64 slots per port. The controller owns the register handle, DMA
   mappings, context table and up to N simultaneous NAL commands.
   Large capacities require substantial fixed storage. Size these
   tables for the calling environment. Supply an authenticated image to
   `start`. The driver clears the unused image tail, publishes DMA and
   waits for both boot and SYS_INIT replies.
3. For each `Setup` prepare `Storage`. Use `wire::context_bytes` for
   private context size. Supply a 256-byte aligned workspace, separate
   input and output arenas and optional 64 KiB metadata storage. Frame
   arena alignment must cover the CPU cache line. Each frame ticket
   reserves a contiguous slot. `Surface` gives relative plane offsets
   including any auxiliary fields, stride, padding and reported minima.
   Multi-plane memory is packed into one slot in device order.
4. Register the instance, issue `Open`, then `Parse` for a decoder or
   `Header` for an encoder. `Instance::plan` returns the complete surface
   and workspace requirements. Replace the private workspace or revise
   the decoder output format before `Init`. A decoder must have at
   least as many output slots as the reported minimum DPB count.
5. Use `Controller::session` and `video::Session::frames` to reserve
   input and output, write input and consume completed slots. Use
   `execute` or `submit` and `wait` for direct commands. Pending
   device-owned slots stay pinned. Read each `Completion` by its
   returned tickets and tag, including delayed pictures. Releasing a
   displayed reference permits reuse only when firmware drops its hold.
   A repeated presentation can share an existing CPU lease. Check
   `Completion::shared` before returning that lease.
6. Use `Instance::queue_eligible` for ordinary frame submissions only.
   Enter NAL mode with `start_queue`, issue `enqueue` and collect
   `wait_next` or `poll` results. Different instances may complete out of
   order. Each decoder submission must contain one complete access unit.
   AV1, BPG, black-bar and slice reporting, external feeds, layout changes,
   interlace, multi-frame inputs, fixed-byte slices, intra-limited rate
   control, adaptive GOP, weighted two-pass and the initial QP estimation
   frame use direct commands. On changing mode, collect residual results
   via `request_stop_queue` and `wait_next`. `stop_queue` consumes them
   internally. Unexecuted requests return to staged ownership only after
   STOP_QUEUE acknowledgement.
7. During `Changing` drain old pictures, parse the next sequence and
   initialize again. During `Resizing` obtain updated memory requirements,
   use `replace_workspace` if needed and `reconfigure`. The next direct
   frame publishes the new layout. At end of input use `Drain` repeatedly
   while needed. Close the firmware context before `detach`.
8. Stop outstanding work before power removal. `suspend` saves firmware
   state. Hold all mappings for `resume`. For teardown use `stop` to
   request bus reset, poll idle and pending counts, disable the RISC,
   reclaim memory and revoke all frame tickets. `into_buffers` returns
   the original mappings and still registered contexts.

Owner calls are serialized. Use a cloned `IrqHandle` to sample pending
interrupts with notification masked. Forward the result to `on_irq` and
poll until drained. The owner reads the live mailbox before acknowledging.
Use a single consumer and synchronize top halves before resetting or
switching to polling. A dropped wait leaves pending tokens available.
A timeout, bad reply or fatal firmware status requires quiescence.
`recover` reboots the retained image. Reopen contexts and resubmit
sequence data. If reset fails or registers disappear, isolate the bus
externally before unmapping any memory.

MFC shares block geometry with [`halos-sbwc`](../../../spec/sbwc) and
split 8+2 geometry with [`halos-s10b`](../../../spec/s10b).
Its lossless ten-bit stream uses 192 bytes per 32 by 4 block. A
consumer of 160-byte blocks needs a separate surface. Firmware
minimums can enlarge either plane, so compare the actual offsets
before sharing a mapping.

## Throughput and bandwidth

Use a `qos::Policy` per calibration and a `qos::Governor` per codec
core. The caller supplies codec weights, capacities in coded Kibit/s,
ascending codec frequencies and ascending threshold tables for mixed
and encode-only workloads. Optional `Reference` entries describe the
read, write and peak kB/s at one UHD frame/s. When enabled, these
entries must cover every submitted stream's `Workload::key`.

* Estimate pre-parse demand with `Workload::decoder`. Use
  `Instance::workload` to start tracking the parsed size, pixel
  format and bit depth or configured encoder tools. Call
  `Workload::sequence` on resolution changes and `observe` after
  decoder completions. For encoder picture controls, retain the
  result of `changed` on acceptance.
* Pass each presentation timestamp in ns to `History::timestamp` and
  each coded buffer size in bytes to `History::packet`. The two
  15-sample windows account for out-of-order presentation, repeats
  and operating-rate overrides. Call `Workload::update` to use the
  measured rates.
* Pass simultaneous workloads to `Policy::plan`. Admission and frame
  scheduling are caller decisions. Inspect `Plan::overloaded` before
  applying the clock floors, bandwidth and optional scenario. Rates
  are kHz. The resulting traffic is in bytes/s. Map absolute requests
  to platform services through `qos::Resources`. The integration in
  `tests/session/qos.rs` exercises ACPM DVFS, shared MIF and INT
  requests and the BTS governor and shaper.
* Use `Governor::apply` for startup reservations and
  `Controller::scale` between direct commands or after stopping the
  NAL queue. Hardware readback sets the firmware watchdog. An
  interrupted update holds off new submissions. Recover any
  interrupted provider transaction first. Then use
  `Controller::restore_scale` to replay the committed resources. If
  the first request failed with no previous vote, retain external
  startup resources, call `Governor::restore` and retry `scale`.
  Hold clocks during core shutdown. Release with `Governor::stop`
  after DMA quiescence.

## Optional routes

`Route` handles the MFC side of HWFC and the display and geometric
distortion correction vOTF ports. Supply endpoint identity, channel
resources and matching live producers or transport muxes externally.
An instance using a route owns it exclusively. The C2SERV register
layout and reader programming are shared with
[`halos-pablo-votf`](../pablo-votf). MFC controls its own linear
reader bank. A separate owner can bind the producer using
`Service::output`. Codec teardown gates the ring clock while preserving
ring enable, following `mfc_core_clear_votf`.

After arming a direct external-feed encode, `producer_input` lends the
published frame as an exclusive DMA view for the upstream engine.
Both engines must use compatible mappings and hardware synchronization.
Stop the writer and release that borrow before collecting completion.
The [GDC handoff test](tests/compose.rs) passes a live NV12 frame
through two C2SERV channels and checks the encoder DMA sample without
an intermediate CPU copy.

`CacheRoute` programs MFC SYSREG cache attributes and two SSMT
cache windows while the core is idle. The caller owns the physical
partition grants. `Partitions::check` validates the corresponding
per-instance `Cache` hints. Both banks propagate the four 16-stream
allocation fields programmed during `Init`. Keep older grants live
until changes succeed and stop routing before returning the last grants.
The integration test allocates and enables three physical partitions
over ACPM, decodes a frame with matching hints, verifies the resulting
read and write attributes, restores the prior routes and returns the
grants.

## Protected operation

The secure path follows `mfc_core_ops.c`, `mfc_core_pm.c`,
`mfc_core_hwlock.c`, `mfc_core_run.c` and `exynos-smc.h`. Keep exclusive
ownership of a security_ctrl core throughout use. Pass its engine and
the platform's required secure firmware IOVA in `security::Security`.
Supply clean `video::Protected<L>` mappings backed by live allocator
leases. The embedding owns their protection, initialization, synchronization
and the authorized firmware image. The host never copies the secure image.

1. Use `Buffers::direct` and `Controller::new_protected` with the same
   protected memory type for firmware, system, instance, workspace and
   both frame ports. `start_protected` obtains separate firmware and
   engine acknowledgements before RISC transfer. Secure reset and the
   secure base belong to the monitor. Firmware must support `MEM_CLEAR`.
2. Use ordinary direct commands, frame tickets and reference retirement.
   A secure producer supplies bitstreams or surfaces. CPU staging and
   readback are unavailable. The driver selects protected metadata routing
   when the firmware supports it. Raw metadata buffers, external feeds
   and NAL queues are unsupported in this mode.
3. `suspend_protected` waits for sleep before dropping IP protection.
   Keep the firmware and all allocations pinned across power gating.
   `resume_protected` reauthorizes the IP before wakeup.
4. `stop_protected` flushes an idle core, drains DMA, releases the IP,
   then releases the firmware. Retry failed releases. A lost reply can
   leave ownership uncertain. After permanent removal, externally reset
   and isolate the core before `release_isolated`. Return the mappings
   with `into_protected_buffers` before reclaiming the allocator leases.

[The secure heap integration](tests/security/trusty.rs) lends six
independent allocations through `gs-secure-buffer`, translates each IOVA
with the Trusty model, decodes after wakeup and reclaims all six loans.
The engine and firmware handshakes use `smccc::exynos::media`.

## Verification

| Area | Tier | Evidence |
| --- | --- | --- |
| Layout and firmware ABI | T3 | Twenty-five Kani harnesses for command/reply spaces, codec IDs, floors, ring wrap, DMA bounds, SBWC negotiation, metadata, encoder fields, cache partition masks, clock arithmetic, QoS and protection invariants |
| Pure computations | T2 | Twenty tests including nine properties cover the 26 raw formats, workspaces, control words, field round trips, offsets, minima and invalid requests |
| Resource policy | T2 | Twelve tests cover history, weighting, throughput, per-picture changes, admission, resource replacement and replay |
| Mapping | T2 | Six tests cover aliasing, invalid binding, capability checks, stale registrations and pre-staged tickets |
| Firmware model | T2 | Forty-two scenarios cover all codec IDs, reference reordering, both queues, 144-frame wrap, updates, DRC, SBWC fallback, MBAFF and interlace gating, metadata, external links, cache routing, live DVFS, IRQs, cancellation, errors and recovery |
| Protected operation | T2 | Eleven tests cover Trusty DMA lending, secure boot, suspend, cancellation, IP and firmware refusal, lost acknowledgements and a 2,161-access removal sweep |
| Register path | T2 | Three core tests include ordering and sync audits, all 1,664 access boundaries and future sizes. A separate route sweep covers 763 accesses |

On x86-64 debug with `ZeroMmio` and `NopHal`, futures for start, direct
execute, queue start, next completion, queue stop, suspend, resume,
recover and stop measure 568, 576, 432, 328, 432, 480, 552, 552 and 472 B.
Protected start, suspend, resume and stop measure 568, 496, 568 and 536 B.
With the performance peer, governor apply, restore and stop measure
1,056, 928 and 1,088 B. Managed clock changes and recovery measure
1,168 and 976 B. All satisfy `Send`. `exynos_mfc_wasm_demo` runs a synthetic boot and
queued decode with bandwidth voting and reference retirement plus secure sleep and wakeup. Criterion targets cover NAL
publication, replies and UHD workspace layout. No benchmark results are
available.

## Known gaps

The model implements register, descriptor, DMA and interrupt behavior
with scripted payloads. It does not run proprietary firmware or perform
video compression. No physical device has been validated. Secure image provisioning, live
switching between protection domains, AFBC layouts, cross-core migration,
kernel buffer sharing, thermal arbitration, remote endpoint control
and platform-specific tuning are outside this crate. The embedding owns
admission control and scheduling across contexts. Confirm capability
flags, memory requirements and firmware compatibility before hardware use.
