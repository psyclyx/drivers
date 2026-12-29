# halos-trusty

Trusty service requests and shared-memory handles for the
[SMC transport](../../drivers/security/trusty-smc/),
[virtio](../../drivers/virtio/virtio/) and
[protected buffers](../../drivers/security/gs-secure-buffer/).
The monitor transport owns the continuation protocol and FF-A exchange
pages. Clients use `Trusty` to issue calls and manage buffer lifetimes.

## Integration

Pin the physical segments, select cache attributes and synchronize the
payload before publishing a transfer. A lend grants exclusive access.
A shared transfer still needs a service-specific protocol for concurrent
access. Retain the returned `Id` until successful reclaim.

Serialize standard requests. Resume a pending operation with the same
`Request` after a timeout. Keep the underlying buffers pinned across
cancellation, transport errors and negative service replies. Withdraw
services and reclaim their buffers before stopping the monitor.

## Verification

[T1 wire tests](tests/wire.rs) and [two T3 proofs](src/proofs.rs)
cover handle splitting and memory attributes. The consuming drivers
exercise fragmented transfers, publication and interrupted recovery
against their T2 monitor models. The host supplies firmware and the
physical mappings.
