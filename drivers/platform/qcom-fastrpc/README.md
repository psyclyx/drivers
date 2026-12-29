# halos-qcom-fastrpc

FastRPC host controller for one GLINK or RPMsg channel with multiple
processes and concurrently submitted jobs. Uses the
[downstream adsprpc ABI](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc_shared.h),
[downstream host](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc.c) and
[mainline FastRPC](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/misc/fastrpc.c) as references.

## Scope

| Component | Support and checks |
| --- | --- |
| Process and utility services | Root and sensor attachment, dynamic creation with image, attributes and signature, persistent static heaps, release, CPU information and capabilities. Simulated process and context bank checks. |
| DMA | Per-session region and positive file descriptor registrations, inline arrays, shared page ranges, multiple overlapping arguments, DMA input and output handles and release lists. Property, model and bounded proofs. |
| Mappings | Legacy page-count, compatible byte-count and modern descriptor map/unmap, static, deferred, protected heap release and VM-managed pages. Simulated lifetime checks and remote alias validation. |
| Scheduling | Generation-tagged contexts, serialized service operations, independent method slots, delayed and out-of-order completion, early indications, wake estimates, optional poll words, notifications, CRC and performance fields. Model and cancellation tests. |
| Transport | Direct simulation and full GLINK, SMEM and IPCC integration. Fence, synchronization and removal checks. |

## Ownership

1. Discover the remote service and bind one `ipc::Packet` endpoint. Supply
   `Config::LINUX` for downstream adsprpc or `Config::MAINLINE` for the
   eight-bit slot layout. Mainline polling needs firmware support and
   explicit opt-in.
2. Authenticate process IDs and access flags in the host. Register
   `Session` identities, dedicated `Region` allocations and per-session
   `Slot` workspaces with `Record` arrays. Every allocation occupies
   dedicated whole pages, including accessible padding. The host manages
   IOMMU mappings, cache attributes, VM grants and deallocation. A
   `Space::Bank` uses a four-bit context tag above a 32-bit IOVA.
   For SMMU-backed jobs, reserve the data and metadata with
   [qcom-dsp-dma](../qcom-dsp-dma), then supply `Port::iova` to this
   controller. Keep the loans alive through `into_buffers` and quiesce
   the remote before retiring either translation.
3. Call `start`, then `begin` with an attach or create operation. For a user
   process, size the dedicated heap with `fastrpc::service::initial_bytes`.
   Use one `Ticket` per job. Ordinary slices are copied before `begin`
   returns. Registered ranges can express aliases in the same job. They
   are exclusive to that job until retirement.
4. Use `try_send` and `poll` from a single dispatcher, or use `wait_with`
   to forward events while waiting for a particular job. `wait` discards
   notifications but preserves all job results. A dropped or timed-out
   wait can resume without duplicating an accepted request. Only unsent
   jobs can be cancelled.
5. Inspect `Completion::result`, retrieve ordinary output by index, then
   retire the job even on an explicit remote rejection. Private original
   records determine the copies. Retained handles remain unavailable
   until the DSP returns their descriptors or releases the process.
   Synchronize access to mapped pages with the remote application.
   `descriptor(session, region, fd)` lends read-only access to a mapped
   zero-offset descriptor, for example to consume a SEE sensor report
   ring. The slot must be retired first. Preserve the mapping until the
   remote service releases the shared buffer.
6. Unmap regions and complete any protected heap release before releasing
   the process. Stop before retrieving the full pool. Static remote
   heaps persist past process release. A transport error or inconsistent
   DMA return pins the channel. Call `lost` on service withdrawal. A
   transport boot change also fails the channel before publishing an
   invoke, inspecting poll markers or accepting completion. Use `after_reset` only after confirming
   remote reset and DMA quiescence. Drain obsolete packets before reuse.

### SM8850

Use `Config::SM8850` and `Space::Wide` with the `reg` of the context bank
for both DSPs. The GLINK channel, contexts and shared metadata did not
change. References are `dsp/fastrpc.c` and `dsp/fastrpc_rpmsg.c` of
`dsp-kernel` in the
[SM8850 modules](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850-modules).

- `Event::Process` tells that a user process ended or crashed.
- `Controller::try_signal` and `Event::Signal` carry the signals of
  `dspqueue`. The host keeps which of the 1024 numbers a process uses.
- Thread bits 26 to 31 hold the priority of a call. The host puts it in.
- The optional pages at process creation are left out: configuration,
  root heap, shared root page and mapping log. The DSP starts without them.
- So are polling without a response, persistent headers by default,
  multi-domain contexts, process dumps and the QRTR transport of a trusted
  VM.

### Physical remote heaps

When the approved VM grant removes host access, pass a
`Region::remote_heap` with the physical `fastrpc::Page`. This matches
the address used by
[the static process service](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc.c#L4089).
It carries no CPU mapping. The peer receives this page without the
context tag applied to normal arguments. Only a static creation or
`Pages::RemoteHeap` mapping with heap permission can use it. The
driver excludes the heap from CPU access, descriptor loans, ordinary
arguments, dynamic process creation and cache maintenance, including
while unwinding a failed call.

Initialize and synchronize the pages before transferring ownership
through [qcom-secure-buffer](../../security/qcom-secure-buffer). Keep
the physical allocation pinned and disjoint from ordinary mappings
throughout the grant. The platform authorizes the remote VM list and
each VM's permissions. Reclaim only after the lease and all claims have
ended and remote access has stopped. Wait for the confirmed return of
host ownership before touching the pages. See
[the SCM and QTEE integration](tests/delegated.rs).

An example is in [the WASI demo](model/examples/qcom_fastrpc_wasm_demo.rs).

## Static service restart

The [service locator and restart listener](../qcom-pdr) and the
FastRPC controller may share a GLINK transport. They use separate
service endpoints. The downstream reference is
[fastrpc_pdr_notifier_cb and fastrpc_notify_users_staticpd_pdr](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc.c).

1. Bind each authenticated static session with `Session::watch` before
   registration. Use the same `pdr::Service` for every user of that
   process. Resolve `lookup()` and select the exact `path()`. Bind the
   resulting service instance to the notifier. Forward its initial
   state and each ordered change to `Controller::report`.
2. Once `status` is accepting, attach to `Domain::Sensors` or open
   `pdr::AUDIO` with `Operation::Static`. Normal access flags still
   apply. The static audio heap can be supplied once per service
   lifetime and remains pinned after process release.
3. Early shutdown blocks publication and descriptor access. A Down
   report with live resources latches retirement. The next Up cannot
   clear that state. Other processes continue to run. Old user
   responses and poll words cannot complete lost jobs. Drain outstanding
   zero-PID root commands with the existing event loop.
4. Inspect `status`. Once the service has stopped and all its aliases,
   remote descriptors and grants have been isolated, call
   `after_service_reset`. The callback reports discarded tickets.
   The controller acquires retired DMA ranges and invalidates only this
   service's sessions. Unresolved root requests and protected heaps
   block selective recovery. When root ownership cannot be confirmed,
   quiesce and reset the entire processor before `after_reset`.
5. Rebind after the next Up, or immediately if the notifier already
   reported it. `idle_descriptor` lends a bounded mutable view before
   remapping. Use this for clearing a shared ring. Keep the underlying
   allocations pinned through any reset, including interrupted recovery.

## Verification and limits

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Payload lengths and page isolation | Invocation, cancellation and domain reset | Method and session validation |

The native suite also passes under Miri with four cases per property.
52 tests exercise direct simulation, property checks, the ten-access
direct removal sweep, a 66-access GLINK removal sweep, 92 accesses during
reboot with an outstanding invocation and all 15 service
listener boundaries during a protection-domain restart. Delegated heap
coverage includes all 12 SCM removal boundaries and physical pages above
4 GiB. See the
[direct sensor integration](../../sensors/qcom-see/tests/direct_rpc.rs)
for reuse after selective recovery. Eleven Kani harnesses cover delegated memory isolation, attachment
scope, service retirement, names, identity, method permissions, host and remote
bounds, aliases and descriptor release. The host-sized futures with
`NopHal`, `HostDma` and a packet queue are 424 bytes for `wait` and 376
bytes for `wait_with` with an empty callback on x86-64. A Criterion target
covers a 512-byte input and 256-byte output. No benchmark timings.

The model mirrors application inputs into outputs and supplies synthetic
statistics. Validation has no live DSP image or physical device. The host
provides file authentication, process policy, buffer pinning and power
votes. Each registered extent must be contiguous in the selected address
space. The driver handles one physical-page descriptor per argument and
one outstanding owner per registered region. It does not expose Linux
ioctls, load shared objects itself, or implement userspace listener RPC
services. The host can issue listener methods through `Method`.
