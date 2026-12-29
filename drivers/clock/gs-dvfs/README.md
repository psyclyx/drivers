# halos-gs-dvfs

ACPM rate requests, policies, margins, fast votes and frequency
constraints. The firmware protocols follow [acpm_dvfs.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/acpm_dvfs.c),
[fvmap.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/fvmap.c) and
[gs-devfreq.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/gs-devfreq.c).

Borrow a snapshot of FVMAP, start one controller per domain, then
use a four-word RPC channel. Fast votes also need a bidirectional
shared table. A vote can be visible after a failed notification.
Reconcile the shared slot before releasing the controller.

For devices that need a minimum clock rate, lend the started
controllers to `clocks::Clocks` and use `clock::Manager`. Release
returns to the lowest permitted operating point. The platform supplies
the permitted range, thermal policy and any actual clock gate. The
caller must read the running value when a firmware cap matters.

A second `clock::Manager` of `clock::Ceiling` votes accepts battery and
thermal caps. A ceiling takes priority over minimum votes and rounds down
to a supported point. It must allow at least one point in the permitted
range. On release the controller restores the most recent requested
rate, using the initial running rate if no consumer has voted yet.
Recover an interrupted change through its original manager before
issuing another request.

Use `opp::Table` to filter a contiguous set of supported points or
`Table::calibrated` to match ECT frequency keys, boot and resume points
to live FVMAP voltages. CPU targets count upward from the lowest
rate. Cooling indices count down from the highest rate. Firmware
junction reports retain their original ECT indices.

`cpu::Cluster` applies CPU policy, hotplug, junction limits and
suspend changes. The caller supplies monitored CPU bits and a
`cpuidle::exynos::Hold` implementation if a live sibling is needed.
After a failed or interrupted transition, `Cluster::restore` replays
the last accepted rate before releasing the hold. Bind multiple
clusters through `cpu::Clusters`.

`devfreq::Manager` orders linked clock changes. A downstream request
propagates its minimum requirement to its supplies, while supply caps
restrict consumers. With `Config::publish_max` off, `Manager::setting`
reports local ceiling changes even when the rate stays constant and
no firmware message is sent. Service `deadline` with `refresh` to release boot
boosts. Use `refresh` to recover ordinary votes, and repeat the
corresponding start, suspend, resume or reboot transition to recover
an interrupted handoff. Upload complete constraint rows through a
separate `constraints` channel. Use `cpu::Combined` to share a rate
channel and provider across CPU and device domains.

These paths follow [exynos-acme.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/cpufreq/exynos-acme.c),
[exynos-dm.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-dm.c) and
[vclk.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/vclk.c).

T1 checks map bounds, frequency rounding and signed voltage arithmetic.
T2 covers both transports, caps, constraint uploads, shared demands,
60 cancellation boundaries across seven linked clock operations,
CPU and device clients on one channel, WASI and an ACPM register
audit with 380 removal points. Seven T3 harnesses check domain IDs,
margin encoding, hertz conversion, cooling indices, dependency order
and constraint selection. No firmware or board
configuration ships here. Hardware timing remains unverified.

The [control futures](tests/dvfs.rs) use ACPM's four-word queue and
shared state table. They are `Send` with `Sync` register windows.
Sizes in bytes on x86-64 in a debug build include the mailbox call.

| Operations | Bytes in the same order |
| --- | --- |
| Start, set rate, wait for the running rate | 480, 472, 304 |
| [Minimum clock request and cap](tests/clocks.rs) | 536, 560 |
| [CPU start, change, restore](tests/cpu.rs) | 536, 640, 560 |
| [Device start, vote, resume](tests/devfreq.rs) | 712, 768, 720 |

The benchmark is compile-only.
