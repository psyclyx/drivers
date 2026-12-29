# halos-google-bigwave

Google Bigwave AV1 encode and decode engine and the earlier decode-only
BigOcean. This host implements the register job interface exposed by
Linux, including priority queues, DMA mapping ownership, shared IRQ
handling, AXI diagnostics, wait deadlines, clock and bandwidth planning,
and optional physical system-cache routing.

## Scope and references

Linux `video/gchips/include/uapi/linux/bigo.h` passes a compiled register
image to the kernel for each frame. The public words, mode controls,
bit-depth flag and IRQ behavior follow `bigo.c`, `bigo_io.h` and
`bigo_io.c`. Mapping ownership follows `bigo_iommu.c`. The scheduler,
operating points, bandwidth and stream attributes follow `bigo_priv.h`,
`bigo_prioq.c`, `bigo_pm.c`, `bigo_of.c`, `bigo_slc.c` and the
`google_bigwave.yaml` binding.

The embedding supplies a trusted private-register compiler and a
matching `Profile`. The profile names each bit mask, DMA pointer and
read-only word in the full mapped aperture. Declare all private pointers,
including references and temporary storage. Only the controller can set
enable, acknowledge interrupts or supply addresses through pointer
fields. Product, capabilities and last AXI addresses are read-only.
The caller supplies zero in every read-only and unrelocated address
word of each job. The profile is an integration contract. It cannot
make an untrusted private codec compiler safe.

## Layout and ownership

- `Controller<M, D, S, N>` has up to 16 sessions and up to 64 active
  mappings per session. It borrows caller-owned register shadow storage
  and consumes the DMA buffers. Images are arrays of CPU-endian dwords.
  Their length matches the mapped hardware extent.
- `map` checks nonzero, non-overlapping 32-bit IOVAs across all sessions.
  Use `check_mapping` before moving a handle when a failed installation
  must return it to the embedding. A mapping grants device read, write
  or bidirectional access. Bindings are sorted by register index. Each
  nonempty range must include all data the engine can touch, fit the
  mapping and start at the specified alignment. Install IOMMU mappings
  and permissions independently.
- Only one queued, running or unreleased job can own a session. CPU
  writes are accepted when idle. DMA publication applies to the entire
  referenced mappings so aliased plane bindings within one mapping are
  synchronized together. Readback is available after confirmed bus
  idle. Other sessions may stage the next transaction meanwhile.
- Priority zero runs first. Equal priorities preserve submission order.
  Cancelling or reprioritizing work can invalidate a previously selected
  `Dispatch`. A snapshot is rechecked at launch. Hardware transactions
  cannot be preempted by a new higher-priority submission.

## Integrating

1. Enable power, bus and register clocks. Construct `Config` with the
   IP revision, register count, expected capabilities and optional
   product ID. `start` verifies identity and drains any inherited work
   under exclusive ownership. Preserve any inherited mappings until
   this succeeds.
2. `open` a session, supply its `Stream` and map its buffers. Write input,
   then `enqueue` a `Job` with an immutable template, DMA bindings and
   tag. The private copy is complete on return.
3. `Controller::reserve` selects the next job and waits until
   `Votes::apply` has acknowledged all requested resources.
   `next_job` and `Policy::vote` expose the individual steps.
   Recover interrupted providers first and then call `Votes::restore`.
   A failed reservation leaves the selected job queued. An empty queue
   retains the active demand until `expire` allows an idle request.
   The Bigwave clock calculation counts high-depth
   pictures twice and clamps first-stepping CSR programming at 166 MHz.
   Memory bandwidth uses unweighted load. Mixed linear decode/encode
   streams request the componentwise maximum of their columns.
   BigOcean uses the unweighted clock column and an external memory
   floor for sustained high load. Load units are 1024 pixels per second.
4. For a live cache grant, `Cache::apply` selects the read and write
   partition overrides for the chosen direction and sets cache and
   allocation policy on all 32 streams. Changing direction restores the
   previous values of fields no longer in use. Apply size changes with
   `resize` after matching the allocation generation at the provider.
5. `execute` combines `launch` with `wait`. A split handler can mask
   notification, sample with `IrqHandle::take_irq`, forward to `on_irq`
   and drive `poll` until completion. The driver saves status before
   acknowledgement and waits for enable and both AXI pending bits to
   clear. It then pulls the whole image and substitutes the original
   IRQ status. Synchronize handlers before changing execution mode.
6. Check `Completion::successful` before reading output. Hardware fault
   completions preserve the interrupt source, overflow client and last
   AXI addresses. Inspect `Session::result` and then `release` its token.
   A client can `cancel` queued work or `abort` a running job. A dropped
   wait retains the transaction and original deadline. A host timeout
   attempts disable. A successful disable leaves a timeout completion.
   A bus timeout keeps the job pinned for `recover` or external isolation.
7. After an idle interval `expire` drops old workload contributions.
   Reduce votes only after the engine is idle. Before shutdown call
   `Controller::stop`, `Cache::stop`, release partition grants and remove
   votes while their resources remain available. Reclaim DMA mappings
   through `unmap` or `close` and `Session::into_buffers`. Isolate DMA
   externally before reclaiming any mappings if the device disappears.

## Protected frames

The secure path follows `bigo_worker_thread` and the padding-size
operation in `bigo.c`. Choose `video::Protected<L>` as the controller's
buffer type, where `L` is a live secure allocator lease. Supply clean
device-only buffers, the correct secure DMA domain and an authorized
`smccc::Monitor`. Keep the engine and monitor exclusive. The platform
owns buffer initialization, protected storage, cache and power votes.
CPU staging and readback methods are unavailable for these mappings.

- `padding` accepts a readable mapping handle, offset and positive
  signed-32-bit length. It verifies the range and returns the monitor's
  W1 value for the trusted compiler.
- `execute_protected` validates the scheduler snapshot, obtains engine
  protection, publishes the frame, captures the result after AXI drain
  and obtains a release acknowledgement. Split-IRQ callers use
  `launch_protected`, ordinary interrupt or wait handling, then
  `finish_protected`. The last step also applies to a completed abort.
- A held or uncertain grant blocks result release, idle power demotion
  and additional dispatches. Use `recover_protected` to quiesce the
  hardware and retry a release. Use `stop_protected` for shutdown.
  After permanent removal the embedding must externally reset and
  isolate DMA before `release_isolated`. `into_protected_sessions`
  returns the intact controller if any lease remains outstanding.

## Clocks and traffic

`Performance` binds a `clock::Provider` and a directional
`interconnect::Path` with their own transports. Bind a dedicated core
clock output and, for BigOcean, an optional separate memory floor.
Apply all changes while idle. The driver reserves directional traffic
before requesting the memory and core clocks, following
`bigo_pm.c:bigo_update_qos`. Table bandwidth is decimal kB/s.
`Bandwidth::traffic` converts each component to bytes/s for BTS.
`tests/control/performance.rs` uses the ACPM DVFS controllers, a
BTS governor and a real dispatch in each direction.

## Verification

| Area | Tier | Evidence |
| --- | --- | --- |
| Public register fields and load policy | T3 | Nine Kani harnesses for status, masks, DMA containment, mode, stream IDs, load, frequency bounds, directional conversion and padding queries |
| Pure calculations and provider | T2 | Nine tests including three properties cover masks, both generations, operating points, bandwidth fallback and interrupted votes |
| Sessions and integration | T2 | Nineteen tests cover both directions, clock and BTS requests, scheduling, cancellation, stale handles, pointer checks, AXI drain, recovery, ACPM grants and resize, SSMT readback and removal across 752 route accesses |
| Protected jobs | T2 | Nine tests cover bounded padding queries, split IRQs, per-frame ownership, lost acknowledgements, timeout recovery, power interlocks and a 118-access removal sweep |
| Core register path | T2 | Three tests cover ordering and synchronization, removal across 150 accesses, `Send` and bounded control futures |

On x86-64 debug with `NopHal` and `ZeroMmio`, futures for start, execute,
wait, abort, recover and stop measure 280, 432, 352, 336, 368 and 376 B.
Reserve and vote recovery with the clock and traffic peers measure 480 and 296 B.
Protected execute, recover and stop measure 488, 400 and 392 B.
The WASI example `google_bigwave_wasm_demo` performs two scripted frame
transfers with resource reservations, an abort and a protected job. The Criterion target builds 512-word image
relocation and publication paths. No benchmark results are available.

## Known gaps

The embedding supplies the private AV1 register compiler, buffer
allocator, secure-world service, and any userspace or DMA-BUF integration. The model
executes scripted DMA operations, checks mapping boundaries and models
interrupt and drain timing. It does not process AV1 bitstreams.
Silicon, codec conformance, observed throughput and system power behavior
remain unverified.
