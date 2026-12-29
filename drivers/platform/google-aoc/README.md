# halos-google-aoc

The Always-on Compute processor publishes services by name after firmware
boot. This driver handles AOC_REQ, signed superbin layout, the Trusty GSA
hardware manager, parameter publication, service discovery and runtime IPC.
It can also take over an already running processor.

## Ownership

Supply a coherent shared mapping with indivisible aligned 32-bit accesses.
The firmware owns one pair of counters per direction. The driver owns the
other pair. Serialize service access with reset. Use `find` to locate a
service, route its IRQ through the platform, and borrow a `Port` with
`open`. Queue calls implement `ipc::Packet`. Ring calls implement
`ipc::Stream`. Check `occupancy().lost` before reading a capture stream.
Named buffers require service-specific ownership synchronization.

For firmware exposing independent input and output services, pass
`Route::new(index, &mailbox, bit)` for each to `pair(rx, tx, h)` in
host order. Both must use the same protocol. The resulting `Pair`
implements `ipc::Packet` for queues or `ipc::Stream` for rings, preserving
separate interrupt routes, counter geometry and ring notification policy.
`reader` and `writer` give directional access to the underlying operations.

For a fresh boot, check the firmware ABI through `Image::interfaces` and
reserve the memory while AoC is in reset. After `stage`, submit the image
header and the physical body address through the GSA loader. Supply an
authenticated Trusty connection to `manager::PORT` for `start` and `stop`.
The AoC manager uses the shared `gsa::Session` codec and polling paths.
Rebind after an interrupted transaction, since replies carry no transaction
number. Keep the carveout reserved through watchdog recovery until the
manager confirms unload. A doorbell transport failure may follow queue
publication and requires recovery before resubmitting a command.

### Reserved heaps and mapped rings

Before staging or adopting an image that uses the standard DRAM tail,
call `reserve_heaps(remote_base, heap::Sizes::LINUX)` and retain the
returned layout. Supply the firmware's DRAM base independently of
the host DMA and physical addresses. Include `layout.parameters()`
exactly once in `start`. The three heap windows are page aligned and
disjoint in both address spaces. The controller bounds the image,
boot parameters, directory and all ordinary service buffers to the
remaining prefix. A handoff requires the caller to know the running
firmware's reservations. If managing heaps externally, reserve their
memory outside the mapping used for service access.

Use `sensor(offset, len)` for an authorized direct-report allocation.
Use `mapped(h, index, flow, storage)` for one direction of a ring.
Choose `Storage::Heap` for dedicated AAudio memory and
`Storage::Service` for an ordinary mapped ring or decoder offload.
The service size limits either backing store. Bindings reject payloads
that alias another service. Keep the directory stable and serialize
all accesses, including external CPU mappings, with rebind and reset.
Packet and stream ports, including both halves of a `Pair`, report
this controller's boot generation through `ipc`. Drop outstanding
client bindings before replacing the controller itself.
Snapshots are scoped to one controller. They carry both the service
index and the `generation` of the successful boot or handoff. This
rejects stale snapshots even on an identical heap after a watchdog.
Read the producer and consumer via `ipc::Cyclic::snapshot`. Write free
space with `write_output` or a fully synchronized external mapping,
then `publish` only initialized bytes. `write_output` cleans staged
fragments immediately so abandoning a window leaves no dirty data
across an unrelated control transfer. Publication flushes both spans
before the pointer and counter and sends no doorbell. `read_input`
copies completed bytes without acknowledging them and detects a
concurrent producer update. Tracking valid input intervals, DMA grants
and lifetime of independently mapped pages remains with the caller.

For sensor or audio clock correlation, `clock` refreshes the raw
directory offset using two bytewise samples. `correlate` brackets the
caller's architectural counter and boottime reads with those samples.
Supply the AP-to-AoC divider. Discard the correlation after reset or
a clock change. The checked path rejects a signed epoch crossing.
For platforms tracking a real wrap, `clock::Clock::wrapping` in
`aoc-command` reproduces the unsigned operation in `sys_tick_to_aoc_tick`.

### Control service and AP sleep

Use one `control::Client::new` per boot with caller-owned allocation
slots. Keep it for the entire generation. The client verifies the
directory, control queue identity and service isolation. A handoff
requires exclusive access, an idle queue and no existing host grants.
Borrow `open(client.service().index, ...)` for each command. Start with
a `begin_*` call and use `step` in a worker or await `finish`. The Linux
service serializes discovery and mappings. Query `Total` followed by
`Info` for each index to enumerate supported counters, then request
`Timed` or `Transfer` according to the advertised format. `Version`,
`Frequency` and `begin_select` cover core identification and the sensor
clock. The caller decides when to request these operations.

1. With the ring or sensor stopped, use `begin_sensor` or
   `begin_audio` to select a free range. Sensor allocations use first
   fit. Playback and capture start at their respective heap origins.
   The decoder uses its own output ring, limited to the advertised
   extent and the eight MiB Linux offload ceiling. The allocator rounds
   the grant to pages and reserves whole granules, 16 KiB by default.
   No part of the reservation may overlap active grants, service
   metadata, the image or another service payload.
2. Wait for `Completion::Mapped`. Firmware sees a nonzero handle,
   translated base and page-rounded size. Use `client.sensor` or
   `client.ring` to access the accepted window. External CPU or DMA
   mappings must respect the returned extent. Stop all users before
   `begin_unmap`. Only release acknowledged allocations after
   `Completion::Released`. Both grant and release clear and synchronize
   the pages. Keep independent allocators out of managed pools.
3. On suspend send `begin_transition(Transition::Sleep)`. Send
   `Transition::Wake` on resume. These are independent of the
   [USF queue power messages](../aoc-channel). Delivery means the
   packet was published and the mailbox write drained. No reply is
   expected. The caller owns suspend policy and sequencing.

Cancellation or a deadline leaves the operation in the client. Only
`Phase::Queued` permits `cancel_unsent`. Reopen the same port and
`finish` a waiting request without retransmitting it. A matching
signed refusal leaves the previous grant state intact. On
`Phase::Uncertain` a packet or acknowledgement may have been lost.
Keep all pages pinned until the old firmware and local DMA are
quiescent. Boot a fresh image and bind fresh clients. Stale grants
are rejected even when all byte offsets and identifiers are reused.

### PCU watchdog recovery

Route the watchdog interrupt to `watchdog`, stop client traffic, then
call `begin_restart` with a fresh GSA manager and a `recovery::Config`.
The driver confirms shutdown and unload before invoking the PCU. Supply
the PCU MMIO subwindow, a dedicated ACPM notification reader and a
sensor supply callback to `restart`. The Linux default watchdog value
is 410,000 ticks. The host supplies a compatible clock, supply count,
timeouts and any adjusted dwell times.

A callback using [gs-acpm](../gs-acpm) can convert
`channel.take()` into `Ok(message.is_some())` or the bus error kind.
For IRQ delivery service `take_irq` and `on_irq` first. The Linux
channel has no payload match or transaction ID. Reserve it for this
reset, drain stale notifications before arming and dispatch each new
event once. The driver rechecks late acknowledgments before another
trigger. Once the attempt budget is exhausted a late acknowledgment
can still complete the reset.

The asynchronous supply callback receives the index and desired level.
Check the actual state before changing it, especially after cancellation.
Return true once verified, false for a retryable mismatch or an error
to interrupt the sequence. Recover the provider before resuming.
The defaults disable in reverse order, wait 150 ms with the sensors off
and enable in forward order. With no sensor supplies that step is
skipped. A final 20 ms settle precedes IOMMU restoration. A cancelled
future retains its rail index and both minimum waits on the controller.
After `State::Restarted` restore the IOMMU, stage and authenticate a new
image, and start it. AOC_REQ stays asserted until then or until an
explicit `stop`. If recovery cannot complete, confirm a platform reset
before releasing any pinned resources.

## References

LineageOS Google 6.1 modules, revision
`25a95e4a29816368c4877c42d7c6865a75236164`.

- `aoc/aoc.c`, `aoc/aoc_firmware.c`, `aoc/aoc_v1.c` for image layout,
  boot parameters, request voting and startup. See
  [the heap and address helpers](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc.c)
  and sizes in `aoc/aoc.h`. The [watchdog reset path](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc_v1.c)
  uses PCU registers, an ACPM notification and `reset_sensor_power`.
- `aoc/aoc_control_dev.c`, `aoc/aoc-interface-zuma.h` and
  `aoc/ion_physical_heap.c` for control commands and allocation lifetimes.
- `soc/gs/drivers/soc/google/gsa/{gsa_core.c,hwmgr-ipc.h}` and
  `soc/gs/include/linux/gsa/gsa_aoc.h` for management transactions.
- `aoc/aoc_service_core.c`, `aoc_ipc/aoc_ipc_core{.c,_internal.h}`
  for service metadata, queues, rings and buffer endpoints.

## Verification

[T1 properties](tests/ports.rs) cover ring traffic and payload extents.
[T2 model tests](tests/) cover boot, services and watchdog recovery.
[T3 Kani proofs](src/proofs.rs) cover queue cursors and heap isolation.

| Component | Evidence |
| --- | --- |
| Execution | 56 native tests and a Miri pass with four property cases |
| Startup and recovery | Shared-memory processor model, GSA loader integration, timeout and rejection tests, register audit and removal sweep |
| Queue and stream | Independent peer, split endpoints, wrapping counts, loss, short buffers, backpressure, notification and randomized transfer tests |
| Heap and mapping | Twelve tests for disjoint DRAM reservations, six boot parameters, DMA order, wrap, aliasing, overwrite, stale metadata and reset. Startup removal now includes heap publication and mapped output |
| Control | Real queues, randomized allocation footprints against a bitmap, independent power counters, cancellation, refusal, malformed ACKs, watchdog epochs and a sweep across 18 mailbox accesses |
| PCU | Queue and buffer ACPM notifications, retained waits, randomized supply counts and timing, retries and a sweep across 56 request, PCU and ACPM accesses |
| Clock | Live offset changes, paired reads, rejected epoch crossings, clock-divider and reset checks |
| Bounds | Property tests on untrusted regions and eight Kani checks covering cursor arithmetic, parameter size, disjoint heaps, allocation rounding, first fit and rail indexing |

The debug x86-64 sendability fixture reports 312 bytes for `stage`, 608 for
`start`, 624 for `stop`, 264 for `control::Client::finish`, 752 for
`begin_restart` and 464 for `restart`. The Criterion targets cover lookup
and 256-byte ring writes. No benchmark timings are claimed. The WASI demo
exercises boot, heap grants, sleep notifications and a PCU restart.

## Limits

The platform supplies signed firmware, ABI compatibility policy, GSA
authentication, Trusty transport, DRAM mapping, sensor regulator
adapters, IOMMU restoration and interrupt routing. The model validates protocol behavior
without performing cryptography or running firmware. Real hardware timing
and cache coherency remain untested. A producer may overwrite a ring, so
readers must run frequently enough to observe 32-bit counter progress.
