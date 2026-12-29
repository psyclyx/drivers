# halos-exynos-dbgc

Samsung DBGC firmware mailbox. Reference files include the LineageOS
[transport](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-adv-tracer.c),
[early lockup detector](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-ehld-ipc.c)
and [scan configuration](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-adv-tracer-s2d.c).

## Integration

Bind one powered mailbox and select the local interrupt half from the
resource description. `start` clears inherited allocations and delivers
the boot notification. `open` checks for a plugin, requests its slot and
validates the returned length, index and register extent. The service
gets a channel with a generation number. Rebuild IRQ views after changes.

Per channel, keep at most one outstanding command. Use polling, IRQ
completion or a one-way notification. An IRQ handler reads the entire
message before acknowledging it. Forward each snapshot to the controller
in order, then collect plugin events with `notice`. Read a remote
exception through `framework_notice` and quiesce dependent users before
calling `recover` with the PMU registers. External reset owners can call
`after_reset` instead. Reopen channels after either reset.

A cancelled wait retains its ticket. Retrieve it using `pending`, then
call `finish`. Repeat the same framework method to resume an interrupted
boot, open or release. `port` exposes a fixed-width `ipc::Rpc` to clients
such as the bus cycle monitor. Its first word is the 16-bit command and
service status. The transport handles flags, doorbell and barriers.

ELD provides CPU online changes, PMU counter assignments, interval and
lockup limits and warning messages. S2D provides firmware scan settings.
The platform owns CPU and interrupt affinity, reset escalation, firmware,
dump storage and crash handling. No physical tests.

## AP debug telemetry

The [two status queries](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/sjtag-driver.c) on the framework channel return
the AP status in the first payload word. `sjtag_time` additionally reads
four bytes from a caller-supplied [snapshot](../exynos-snapshot/) view
after the reply fence. Serialize use of that exchange area. An interrupted
query can resume only with the same operation and timer address. The
platform keeps the reservation mapped until completion or reset.
[GSA](../../security/google-gsa/) supplies its own independent report.

## Early hard-lockup detection

[exynos-ehld.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-ehld.c)
uses a pinned retired-instruction counter and
[shared snapshot words](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-utils.c) for each participating CPU. See the
[status codes](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/soc/google/exynos-ehld.h) and
[header layout](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/soc/google/debug-snapshot-def.h).

Give `ehld::Monitor` exclusive access to an ELD plugin and an uncached
snapshot header. The physical layout allows up to 16 CPU slots. Supply
the possible mask, sample interval and warning count. Call `online`
locally with the CPU's PMU, then `start` after binding the initial set.
Schedule each `Sampler` on that CPU at the supplied interval or on a
local tick. Use `idle` before CPU power loss, `inactive` when PMU
sampling stops, and `wake` on resume or failed idle entry. Quiesce the
samplers across system suspend, firmware reset and CPU removal.

A plugin lockup notification carries the affected CPU and counter.
The per-CPU `IrqHandle` reads and marks the associated status. Poll all
eligible CPUs after a notification to cover coalesced reports. The host
chooses any escalation or diagnostic capture policy.

A cancelled command keeps the PMU reference until an acknowledged
unbind. Retry with the same provider. After a confirmed firmware reset
and transport recovery, pass a new channel to `after_reset` and use
`start` to restore the assignments. System and idle suspend votes can
overlap. Stop the monitor, call `offline` locally on remaining CPUs and
close the channel once the monitor reaches `Stopped`.

## Verification

T1 tests header flags and service limits. T2 exercises both interrupt
banks, simultaneous channels, released handles, delayed and malformed
responses, cancellation, power cycling and removal over 202 accesses.
The model accepts caller-provided service handlers. T3 checks assignment
bounds, command flags and ELD and S2D indices. The WASI demo receives an
early lockup warning after sampling the Arm PMU model. Criterion builds frame construction benchmarks.

Debug x86-64 Send futures occupy 480 bytes for start, 488 for opening a
channel, 432 for a request, 512 for status, 528 for the timer, 520 for ELD control and 568 for stop. The ELD monitor uses 736 bytes for online, 760 for
start, 744 each for suspend and stop and 728 for offline. A separate
416-access removal sweep exercises ELD with the Arm PMU and snapshot
models. Tests cover concurrent suspend votes, interrupted binding,
reset and replay, status acknowledgement and the snapshot layout.
