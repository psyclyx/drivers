# halos-lwis

Event fan-out, transaction triggers and periodic scheduling for the
Google Lightweight Imaging Subsystem.

## Scope and Linux files covered

The core follows `lwis_commands.h`, `lwis_event.c`, `lwis_device_top.c`,
`lwis_transaction.c`, `lwis_fence.c` and `lwis_periodic_io.c`. Event
identifiers retain the device, code, IRQ, overflow and transaction
fields of the Linux interface. The API uses borrowed slices and typed
handles. File descriptors, user pointers and Linux queue allocation
belong to the caller.

## Layout and ownership

- `event` provides a sorted caller-owned table, 64 client subscription
  bits per event, first/last physical votes through `Source`, independent
  one-shot delivery and cross-device forwarding. A hardware overflow is
  an additional notification with the next counter on the same base ID.
- `queue` stores regular and critical notifications in separate bounded
  FIFOs. The caller chooses payloads. A reserved overflow slot records
  dropped regular notifications without evicting prior results.
- `top` provides the 16-byte scratch bank and 10 ms heartbeat.
- `trigger` evaluates exact, next and repeating event matches, fence
  prerequisites and joins of up to 16 distinct inputs. Each input can
  resolve only once.
- `schedule` owns registration slots and a bounded occurrence queue,
  including separate tickets for repeat activations. It supports
  priority, minimum delay, level triggers, periodic batches, up to
  eight completion fences and cancellation of nested jobs.

## Integrating

Build a `Broker` over `Tracker` rows, one for each subscribed or forwarded
event. Attach a device implementing `Source`. Serialize configuration,
IRQ delivery and shutdown externally. `Broker::set` commits a local
hardware change only on provider success. Reuse an uncommitted snapshot
after a failed one-shot release when the device allows retry.
Call `Broker::emit` with the acquisition timestamp, and forward every
`Delivery::events` element to subscribers and interested schedulers.
The queue mask selects only clients requesting a queued copy.
`Broker::forward` preserves remote timestamps and counters.

Use a `Scheduler<T, N, Q>` per serialized worker. Choose a small copyable
program handle `T`, registration capacity `N`, and occurrence capacity `Q`
large enough for the maximum simultaneous fan-out. Supply coherent
counter and producer-fence snapshots to `submit`, followed by `event`,
`signal` and `advance` notifications. A `Backpressure` error consumes
nothing. Drain eligible work and retry the exact notification.
`Fanout` means the individual notification exceeds the entire queue.
Periodic deadlines preserve cadence and skip missed timer intervals.

`dispatch` returns at most one in-flight occurrence. A missing program
means a prerequisite failed. Always call `finish` with its ticket.
Store the result, then publish the completion event and signal fences.
`publish` is false for intermediate periodic results. Use `cancel` or
`flush` after returning in-flight work, and `Broker::close` to remove a
client's votes. Only mark bounded non-sleeping programs for event-context
execution. The device executor must independently check that contract.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Events, queues and scratch | T3 | Nine tests including two properties and three Kani harnesses |
| Triggers and scheduling | T3 | Twelve tests including two properties and three Kani harnesses |

The core has no MMIO, DMA, control futures or separate device model.
Device-level audits, removal tests and WASI integrations belong to the
implementing drivers.

## Known gaps

The embedder provides worker wakeups, monotonic time, cancellation of
in-flight hardware operations, external fence lifetime and per-device
program execution. Independent workers must serialize access to any
shared bus. The library does not implement the Linux ioctl, allocator,
file descriptor or process ABI.
