# halos-clock

Shared clock requests and minimum-rate voting. A caller binds a
`Provider` to its transport at request time. `Manager` allocates one
slot per live consumer/output pair and gives each consumer a `Port`.
It propagates only changes to the maximum demand. A gate request
keeps the output enabled without pinning a rate.

For a provider with independent frequency ceilings, a second
`Manager<I, N, Ceiling>` propagates the lowest active limit. Upper
bounds take precedence over conflicting minima. The provider retains
the requested rate so a release can restore demand. Serialize the
two managers against the provider, including error recovery.

T1 compares changes against a rate array. Kani proofs cover both
merge laws. The T2 provider model tests failed and cancelled updates
and restoration. Clock topology, hardware rounding, voltage dependencies
and enable order belong to the provider driver.

`Pair` issues two related requests in dependency order and retains both
plans across an interrupted change. Use it directly for a provider or
over a dedicated manager port. Restore a failed provider and manager
before restoring the pair. A full provider reset also requires a fresh
manager or replay of its table. Kani checks order and rate conversion.
The provider model tests partial transitions and cancellation.
