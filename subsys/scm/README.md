# pure-scm

Qualcomm Secure Channel Manager request formats and memory transactions.
The [SCM driver](../../drivers/security/qcom-scm/) implements the monitor
transport. Clients use the `Scm` trait and own any longer-lived grants.
See Linux `drivers/firmware/qcom_scm.c` and the individual service
references in [the source](src/).

## Integration

Start the transport and serialize its scratch storage. The transport
may yield before retrying a rejected request. After firmware accepts
a request, complete the exchange before yielding to another caller.
The service owns the final interpretation of returned registers.

Use `memory` to construct and publish assignment lists. Supply pinned
physical addresses and keep every descriptor and payload valid until
the operation completes. The [secure buffer driver](../../drivers/security/qcom-secure-buffer/)
coordinates these transitions. Use `bridge` for shared-memory registration
and `display` for display stream handoff. Revoke outstanding grants before
releasing the memory or stopping the transport.

## Verification

[T1 tests](tests/) cover descriptors, bridge requests, register access
and multimedia arguments. The [model](model/) supplies the service
boundary for T2 driver tests. [Eight T3 proofs](src/proofs.rs) cover
argument bounds, VM masks, page ordering and media windows. The caller
validates firmware availability and resource ownership on hardware.
