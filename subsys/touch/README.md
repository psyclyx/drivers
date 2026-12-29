# halos-touch

Shared type B multitouch slot frames for ten-object digitizers. A driver
returns a verified snapshot. The kernel's tracker turns it into ordered
slot releases, new tracking IDs and axis changes. Coordinates remain in
device units so rotation and display scaling stay with the consumer.

`tests/events.rs` replays randomized snapshots, checks tool changes and
holds one slot through a 16-bit ID wrap. The Kani harness checks all slot
numbers including duplicates and suppression with `Frame::remove`.

The optional `power::Session` orders IRQ synchronization, supply votes,
pin selection and controller commands. Implement `Panel<B>` over the
panel bus and provide `Platform` for electrical operations. Use
`prepare` for pre-start maintenance or call `start` directly. Hold bus
ownership for every transition, ceding it only after `suspend` or
`stop` succeeds. A true return from `start` or `resume` means the IRQ
line is already asserted. After cancellation or failure, recover the
transport then stop with the same platform before trying a new start.

`suspend_wake` keeps the panel and IRQ armed for a low-power gesture.
`reload` quiesces the interrupt, restores the application and re-enters
the previous active or wake mode. Keep exclusive bus ownership through
both transitions. Release old contacts on any reset. The borrowed
`control::Panel` worker retains four acknowledged settings and replays
them in a fixed order after a download. Only a panel with its own reset
line can request an automatic download retry. The display owner handles
shared resets. `gesture::Gesture` keeps the original code alongside the
normalized action, direction, score and intermediate points.

Eight tests cover tracking, IRQ ordering, reentry rejection, activation
failure and cancellation during cold start and retained wake reload.
Two Kani harnesses check frame operations and independence of settings.
The tracking functions remain independent of power and bus state.
