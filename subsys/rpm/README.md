# halos-rpm

Qualcomm RPM resource votes as in `include/soc/qcom/rpm-smd.h`.
A client supplies already aggregated active and sleep values for one
resource. `Fields` coalesces keys in caller-owned storage. `Rpm` leaves
encoding, transport and any sleep buffering to the adapter.

The T1 merge test compares against a map. A Kani harness checks
replacement, invalidation and capacity. The recording T2 adapter keeps
the two power contexts separate and injects client-visible errors.
The interface covers scalar 32- and 64-bit values and zero-length
invalidations. No platform resource assignments are built in.

The `sleep` module separates bounded submission of deferred votes from
wake timer setup, synchronous notification and interrupt replay. The
CPU power coordinator owns sequencing and error recovery.
