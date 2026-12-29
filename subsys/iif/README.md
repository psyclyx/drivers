# halos-iif

Google direct inter-IP fence tables for accelerators, host and camera
processors. The wire ABI comes from Linux `gcip/iif/include/iif/iif-shared.h`.
Table, signaler and waiter behavior follow `iif-fence-table.c`,
`iif-direct.c`, `iif-manager.c` and `iif-fence.c` in the same tree.

## Ownership

Supply two independent coherent DMA buffers, each at least 128 KiB, with
identical contents visible to every participating processor. Keep them
pinned until the last command and unblock notification have drained.
`Grants` reserves a subset of the 1,024 IDs per producer. The manager
touches only allocated entries. Use `Grants::EXCLUSIVE` only with sole
ownership of the tables. Serialize the manager and keep handles attached
to their original manager.

`create` initializes a single-use or reusable fence and returns a
generational handle. A successful `submit` commits input waiter bits and
claims output signalers before queue publication. Retain its `Submission`
until `finish` succeeds. A request rejected before queue publication can
use `withdraw`. Preserve the power and mapping references indicated by
`required` across outstanding waits and unblock deliveries.

## Completion

* Device producers publish progress in the signal table. `refresh`,
  `wait` and `finish` validate and observe it. A response that races ahead
  of a signal leaves the submission live for retry.
* `Completion::Host` signals host output fences. `Completion::Quiesced`
  substitutes a failure only after the hardware is halted. Account for
  observed completions before aborting outstanding producers.
* `subscribe` and `advance` support three reusable timeline intervals per
  wire entry. `take_update` drains coalesced progress. Send host-generated
  wakeups using `delivery` and commit each with `delivered` after the
  processor's mailbox accepts the fence ID. Retry on queue pressure.
* `retire` rejects live submissions and pending unblock notifications.
  Persistent mappings, file descriptors, kernel event routing and device
  power control belong to the consumer. This crate implements the direct
  backend. It has no kernel or firmware dependencies.

## Verification

`scripts/check.sh -p iif` covers 13 tests, including two generated test
families, and seven Kani proofs. Miri passed all 13 tests. Simulated
device-side writes exercise completion races, partial signals, error
substitution, retry and DMA synchronization. The bounded wait future is
Send and measures 352 bytes in the native debug build. Hardware and
firmware validation remain outstanding.
