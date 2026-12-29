# halos-perf

Pinned hardware performance and activity counters. The interface covers
the local event groups used by Arm memory latency and compute monitors.
Providers own bank programming, counter-width extension and overflow IRQs.
The caller owns CPU affinity, hotplug and multiplexing.

Use one group per sampling domain, with optional fields for measurements
that are unavailable. Repeated selectors share a single handle and read.
The API retains partial bindings for retry or release. It is synchronous
and allocation-free. Tests cover failure during both bind and release.
Properties and Kani check the alias map.
