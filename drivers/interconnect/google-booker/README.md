# halos-google-booker

Booker coherent interconnect reliability driver. Register layout,
firmware lane order, interrupt classes and error metadata follow the
LineageOS [Booker CI driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/bookerci.c).

## Integration

The caller supplies a physical configuration base and one resource per
node, including the configuration manager at offset zero. Pass the banks
that firmware authorizes. Node identities come from NODE_INFO. Routing
IDs can repeat across classes. Duplicate logical IDs within a reporting
class prevent activation.

Use the shared Samsung SMCCC register service for all calls. Reads use
the high word first. Writes start with the low word. The driver saves
the initial reporting controls of each managed node before changing it.
Mask interrupts before `stop`. On a failed transition, call `restore`
until all saved controls have been restored or the bank has been reset
by its owner. Reprobe on the next `start`.

Route each error or fault interrupt to a security domain. Read a
`Pending` snapshot and consume it with `take_irq`. The returned record
contains validity, address and syndrome information, including memory
tag and cache correction fields. An acknowledgement error travels with
the record. If the high write fails, the low write may already have
cleared the latch. Mask and rescan. An unmapped bit remains pending in
hardware. The caller handles escalation and recovery of the parent line.

## Verification

T1 covers node slots and CHI syndrome fields. T2 exercises all four
interrupt routes, stale and unmapped summaries, both lanes of interrupted
writes, retryable restoration, exclusion of ungranted banks and removal
across 68 accesses through the simulated monitor. T3 checks apertures,
summary mapping and two report formats. The WASI demo handles a cache
ECC report. No physical tests.
