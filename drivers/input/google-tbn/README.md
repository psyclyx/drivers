# halos-google-tbn

## Scope and Linux sources

Touch bus arbitration between the host and an always-on coprocessor.
Both packet and two-line GPIO protocols follow
[`touch_bus_negotiator.c`](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/touch/common/touch_bus_negotiator.c),
[the packed event definitions](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/touch/common/touch_bus_negotiator.h)
and [the AoC service](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc_tbn_service_dev.c).
The sleep, handoff, acquire and wake sequence is illustrated in
[`goog_touch_interface.c`](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/touch/common/goog_touch_interface.c).

## Wiring and ownership

- Keep one controller per physical bus. Register each independent
  claimant. Use `handoff` only for a verified boot owner. A host
  handoff assumes all registered users are active. If ownership is
  unknown, start with `Demand::Acquire` or `Demand::Replay`.
- For AoC, open the queue named by `SERVICE` and lend its packet port.
  Provide room for 8-byte requests and up to 64-byte incoming events.
  For GPIO, configure the AP output and coprocessor input externally.
  Both lines are logically high for coprocessor ownership, with
  independent electrical inversion supplied through `gpio::Line`.
- With an AoC port, use `check_link` when importing a verified
  handoff. The controller binds the reported packet generation.
  A different boot, including a change in generation support, revokes
  every physical grant and cancels the pending request. A replacement
  controller or a reset within the same boot needs explicit `invalidate`.
- Request ownership before touching the controller. `access` borrows
  the SPI or other bus until the transfer completes. Keep raw bus
  access private to the same arbiter. An acquisition is idempotent
  for a user. Multiple users share one physical grant. Use `access_on`
  on a new transport lease to recheck its boot and hold the lease
  across the bus transfer. Drain in-band resets first.
- Raw claim users quiesce transfers and IRQ delivery and put the touch
  device to sleep before releasing their final request. A negative
  acknowledgement leaves the previous claims in force. Device access
  remains blocked while a handoff is pending.
- For bounded waits, call `change` with a wake gesture handler. It uses
  the Linux 500 ms acknowledgement bound and a separate bounded send.
  An interrupted future can be resumed through `finish`. An external
  scheduler can instead call `begin_on` and `step`. Set a deadline and
  call `abort` on expiry. Once published, a command is never resent
  automatically.
- Poll the service on incoming data while idle. Route gestures, signed
  orientation and the acquisition wake flag to the input layer. On
  reset or ambiguous ownership, quiesce the host and re-establish the
  service. `Demand::Replay` restores the last successful user mask with
  a fresh command ID. Process reset notifications before new transfers.
- Release and unregister each user, then stop. The physical mux,
  regulator provider, IRQ routing and operating system wake locks
  belong to the host.

## Shared panel worker

Use `panel::Handoff` with a dedicated registration. Supply a receive
budget larger than the maximum queued burst. `Controller::drain`
continues past stale acknowledgements and fails closed if the queue is
still busy on its final probe. A reset, transport loss or saturated
budget revokes every user's electrical access, even across replay by
another user. Give each worker the same saved platform state, link and
host controller on every call.

1. Hold the host awake. Pass a `touch::power::Platform` and a
   `touch::power::Panel` to the worker. `activate` confirms arbitration
   before power up, pin selection, reset and vendor start. `prepare`
   first is optional for maintenance or starting a private bus adapter.
   Use `Handoff::access` for every transfer. Service an interrupt already
   asserted on activation without waiting for an edge.
2. Run `service` on hub notifications and before panel IRQ work. On
   loss, call `Controller::invalidate` and service all active panels to
   mask and drain their IRQs. Keep pins fenced until the transport is
   restored. The next worker operation replays confirmed claims.
   Reactivate revoked running panels with a policy that does a full
   vendor reload. A stale maintenance lease needs `stop`.
   When only the sensor resets, release tracked contacts and call
   `reload` with a full vendor start policy. It keeps the existing
   grant and rails, drains the IRQ, restores settings and returns
   the sampled attention level. A cancelled reload requires `stop`.
3. `suspend` masks and drains interrupts, puts the vendor into its
   low-power mode and selects sleep pins before yielding the claim.
   Release host touch slots and the wake lock. Rails stay voted for
   hub use. Retry an interrupted or rejected handoff without reissuing
   the sleep command. `activate` requests the bus and restores the
   panel before unmasking the source.
4. `stop` acquires a powered panel even after an interrupted vendor or
   electrical operation, then stops the panel and releases ownership.
   Arrange for the peer to stop using shared rails first.

### Low-power wake contact

Forward `lptw::Watcher::gesture` notices to the fingerprint sideband.
Arm with the acquisition result and time after resume. Supply the
tracking rectangle in native controller units. The first verified frame
before 40 ms selects at most one matching slot. Run `frame` before
`touch::Tracker::apply`. The slot stays hidden until lift, even after
the up notification on region exit. Schedule `tick` at the returned
deadline and serialize it with frame submission. If release notification
fails on lift or timeout, the optional center and slot describe the
Linux cancellation fallback within 500 ms of acquisition. The host
decides how to represent cancellation. Call `reset` on loss or suspend
and deliver any remaining release.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire and ownership | T1/T3 | Packed vectors, four property tests, eight Kani harnesses |
| Packet and GPIO | T2 | Inverted lines, stale replies, timeouts, explicit rejection, replay, cancellation and removal |
| Panel and wake | T2 | Vendor INT2 sleep, active IRQ on wake, abandoned supply vote, negative grant, stale maintenance, multi-user replay, timer races and QBT sideband |
| End to end | T2 | AoC DMA queue and mailbox, Exynos pinctrl and USI, Synaptics TCM SPI report, gesture suppression, sync and fence audits and removal at 1,117 MMIO accesses, plus 26 boundaries across two AoC boots with identical queue geometry |

All 39 tests passed natively. Miri covered the 14 panel cases, including
reload and interrupted recovery. A prior Miri run covered 34 tests with
four cases per property. The WASI example demonstrates four logical changes
using two physical negotiations and a filtered wake contact. Debug
x86-64 future sizes are 384 bytes for a packet or GPIO change, 344
bytes for packet completion, 2,192 for panel activation, 2,160 for
reload and suspend, 248 for service and 512 for stop. Criterion targets cover
packed gesture decoding and local request changes. No benchmark
measurements.

## Known gaps

The caller must fence physical access after peer reset, retain exclusive
bus ownership through the handoff and serialize user changes. GPIO
reports ownership only. Its acknowledgement carries no sequence number
or low-power wake data. Hardware routing, coordinate transforms, host
notification delivery and frame ordering remain external. Tests use
simulated devices only.
