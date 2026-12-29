# halos-exynos-snapshot

Exynos / Google GS debug snapshot (DSS) interface for the ARM64 firmware
layout with nine CPU slots. This driver handles retained RAM, the early
lockup monitor's shared header, the EL3 watchdog interface and the separate
kernel metadata page. Bootloader and kernel code supply their own policy,
notification entry points, physical reservations and event producers.

## Firmware formats

| Reference | Interface |
| --- | --- |
| [Header definition](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/dt-bindings/soc/google/debug-snapshot-def.h), [setup](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot.c) and [reset handlers](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-utils.c) | Retained prefix, SLC windows, PMIC and bootloader status, per-CPU images, reboot codes and panic string |
| [Record declarations](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/include/soc/google/debug-snapshot-log.h), [kernel hooks](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-built.c) and [event logging](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-log.c) | Fourteen typed arrays, independent circular cursors per CPU or frequency domain, suspend timing and ITMON backup records |
| [Suspend diagnostics](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/pixel-suspend-diag.c) | Start-slot completion and timing between action markers |
| [Quick dump](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-qd.c) | Firmware names, physical and virtual ranges, attributes and position-dependent magic |
| [GKI definitions](https://android.googlesource.com/kernel/common/+/refs/tags/android14-6.1-2026-03_r26/drivers/android/debug_kinfo.h) and [vendor half](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot-debug-kinfo.c) | Two packed metadata blocks, each published under a checksum and magic |
| [Watchdog notices](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/hardlockup-debug.c) | EL3 registration, panic notification, pending FIQ identity, per-core status and cache-flush completion |

## Integrating

1. Bind each enabled reservation once in any order. Use physical bus
   addresses and stable, uncached mappings. The header is exactly 64 KiB.
   The optional quick directory and watchdog parameter allocation are
   auxiliary pages outside the total header size. Leave either one out if
   unused. The controller checks all sizes, alignments and aliases before
   writing.
2. Inspect `previous` before `start`. Collect prior data before handing
   the mappings to this boot. Starting clears the transient tail from
   0x300 and the boot-local regions. It retains the PMIC words, BCM, S2D
   and ITMON payloads. The ITMON latch starts a fresh epoch. A disabled
   policy or a valid retained no-dump directive prevents a new publication.
3. Start [DBGC](../exynos-dbgc/) after header initialization. DBGC owns
   the counter and status words at 0x440 and 0x480. These remain disjoint
   from panic and power records. Serialize the remaining producers.
   `record` accepts host-provided timestamps and data. Set the log depth
   and domain count to the firmware build dimensions, including unused
   slots. The default event layout occupies 4,218,880 bytes before any
   additional reservation padding.
4. If using the multi-stage [watchdog](../../watchdog/exynos-wdt/), place
   the host's trusted, instruction-synchronized resume routine at
   `lockup::RESUME..lockup::PENDING` in a coherent parameter page before
   registration. The driver leaves these bytes intact. The host must
   install the exception entry and map CPU IDs correctly. The Linux
   `exynos_smc` wrapper passes full native-width arguments for these two
   vendor calls, including the exception entry and a 36-bit DMA address.
   A monitor conduit must preserve those arguments. Never combine
   `Item::Lockup` with quick dump. The fourth firmware status marker and
   the directory pointer both occupy 0x660. The driver rejects the pair.
5. Record the first register images per CPU with `context`. Call
   `complete_lockup` only after all participating cores have saved their
   state and the host has performed cache maintenance. Use `finish` once
   with the final reason. Preserve the enabled header through reset.
   `stop` withdraws a publication after isolation. An outstanding or
   ambiguous watchdog registration keeps its mappings pinned until
   `after_monitor_reset`.

For diagnostic suspend logs, use `record` for action markers and
`Format::suspend_index` to convert their byte offsets to ring indices.
`begin_callback` issues a single-use handle to the start slot. Pass it to
`end_callback` on the same controller, even if the work finishes on
another core. Slot reuse, a backwards clock and intervals of 2⁴⁸ ns or
more reject completion. The handle disambiguates repeated device names.

`suspend_timing` sums callback durations across wrap, including work that
ran in parallel. Adjacent action markers use wall time. Read a previous
boot with its original dimensions, a quiescent ring and the two saved
action indices. They must belong to the same ring traversal. A zero
duration can mean an incomplete callback. The host decides which
actions and deadlines matter and how to respond.

Publish generic kernel metadata only from a trusted packed record. If
the kernel already owns the first half, `kinfo::update` verifies it and
updates only the vendor half. The driver never follows metadata addresses.

## Debug telemetry

`sjtag_enabled` reads the [global EL3 flag](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/debug-snapshot.c#L85).
It accepts only a boolean reply. The [DBGC driver](../exynos-dbgc/)
queries the AP's hardware status separately. While running, borrow
`sjtag_timer` for the timer query. Keep the mapping and exchange area
reserved until the command completes or DBGC resets. The other 252
bytes of the firmware area stay untouched by this query.

## Verification

| Tier | Coverage |
| --- | --- |
| T1 | Layout partitions, malformed dimensions, schedule-independent cursors, 48-bit suspend timing and metadata checksums |
| T2 | 25 tests, also run under Miri, including DBGC and Arm PMU integration, reset handoff, monitor failure, all 15 DBGC and ten monitor removal points, cache sync and fence audits |
| T3 | Nine Kani checks for reservations, aliases, event offsets, layout size, context slots, suspend intervals, publication markers and CPU identity |
| Reference | A separate comparison with compiled C structures matched 57,344 event records, 4,096 vendor records, the base header and the 48-slot directory byte for byte |
| Reference | The compiled C callback and timing routines matched 131,072 intervals with 983,040 out-of-order and in-order completions and 544 wrapped intervals |

The borrowed controller occupies 288 bytes on x86-64. Operations are
synchronous. The WASI example carries a saved core and a panic reason
across simulated boots. The benchmark compiles without a timing run.

## Known gaps

The monitor model validates register frames, routes and parameter fields.
It supplies test data without executing exception handlers. The host owns
privileged register collection, trap entry, cache maintenance, interrupt
delivery, persistence and reset. Linux-only hooks, private `dss_param`
pointers, symbol lookup, optional task and stack collection, arbitrary
SFR ranges and debug policy changes are outside this interface. The
quick directory covers only the supplied DSS reservations and enabled
event arrays. No physical reset or firmware registration was tested.
