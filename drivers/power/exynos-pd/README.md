# halos-exynos-pd

Runtime power islands and system sleep for Zuma PMUCAL. The 26 domain
descriptors identify PMU_ALIVE request and status words, CMU and SYSREG
retention, conditional PLL relock and the embedded island sequence.
Register offsets are relative to caller-supplied mappings. Firmware
receives the caller's optional trusted-context identifier.

## Integration

- Bind `syscon::Syscon` for PMU_ALIVE and a `Bank` per required
  auxiliary window. Use `Domain::uses`, `Mode::uses` and
  `system::init_uses` to select the appropriate sets.
- Allocate `Domain::words()` words per domain and `Mode::words()`
  for the chosen suspend mode. The largest local image uses 245 words.
  Sleep uses 559 words, sleep with SLC monitoring uses 548.
  Firmware-owned state and diagnostic samples are never written back.
- Start after clocks, security and regulators have been handed over.
  Quiesce the devices first. Release shared dependencies after power
  down. For HSI0 this includes coordinating S2MPU and PHY power.
  A cancelled or failed transition retains its current stage. Call
  `set` with the same target to complete it. The driver checks the PMU
  configuration bit before reissuing a request with a lost reply. This
  keeps retries away from the powered-down clock block.
- Use `system::initialize` at reset time if firmware has not applied
  the calibration sequence. Supply the actual regulator and oscillator
  counts. Prepare wake masks first, then call `System::prepare`,
  enter the selected idle state and run `System::resume`. Early
  wakeup uses a separate clear/acknowledge path. CPU status and
  CPU_INFORM slot selection are independent of logical CPU numbering.

## CPU and system transitions

`idle::Controller` owns online and idle membership, last-core
detection, busy votes, external idle inputs, CPU hints, hotplug and
SICD. The caller maps the NSCODE page and supplies the logical-to-PMU
slots, timings, group membership and entry masks. Use `set_busy` under
the domain lock. Allow system entry after flushing ACPM and clearing
activity and wake vetoes. Release the domain lock while executing
`Entry::run` with PSCI. The first returning CPU acknowledges shared
state, even when a different CPU performed the last entry.

The driver reads back CPU hints and checks the remaining time for each
selected level after programming wake sources. A missed deadline unwinds
the entering CPU and leaves earlier votes in place. If reading the
firmware cancellation flag or disabling a wake bank fails, retry
`exit` on the pending CPU before making another request. The pending interrupt mask
is sampled once per acknowledgement. A retry preserves newly asserted
bits outside that mask.

The `cpuidle::exynos::Hold` interface keeps an online cluster awake
during ACME clock transitions. An active hold still permits core C2.
It prevents cluster collapse, system idle, membership changes and stop.
Give each cluster one owner and replay the hold before recovering a
cancelled clock request. Release it after firmware acknowledges the rate.

`suspend::Controller` uses `cpuidle::exynos::Wake` and
`cpuidle::exynos::PowerStats` to drive system suspend. Set wake sources,
test the optional modem interlock and record the ACPM count before
entering firmware. A failed preparation needs `abort` while in
`Arming`. Use `resume` after firmware returns. Both paths allow retry.
The first valid wake sample fixes the early-return decision until the
restore has finished. The driver checks PMU status at the end of
a context save and after each group of clock writes. Interrupted saves
remain unpublished. If a mapping is temporarily lost during restore,
reestablish access to the same hardware before retrying the interrupted
section. Permanent power loss requires the host to reinitialize the device.

Pass the suspend provider's vote to `suspend::Modes::select`. A live
endpoint alone never requests a different CAL sequence. With no provider,
pass `None`. The [Zuma Pro build](https://github.com/LineageOS/android_kernel_google_gs-6.1_devices/blob/ba698eb0f2346c989675398171b045d486534f60/google/zumapro/BUILD.bazel#L55-L56)
selects the [DWC driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/pci/controller/dwc/pcie-exynos-rc.c#L5783-L5786)
which leaves this callback unregistered. Consequently,
[system PM](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-pm.c#L201-L212)
uses the normal sleep sequence even when an alternate index is advertised.

## Reference

The GPL-2.0-only register data derive from Samsung's
[Zuma calibration tables](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/zuma),
specifically `flexpmu_cal_local_zuma.h`, `flexpmu_cal_system_zuma.h`
and the CPU and hint headers. See [pmucal_rae.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/pmucal_rae.c)
for register operations, [pmucal_local.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/pmucal_local.c)
and [exynos-pd_el3.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-pd_el3.c) for trusted transitions,
and [pmucal_system.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/pmucal_system.c) for suspend.
[CPU PM](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-cpupm.c),
[system PM](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/exynos-pm.c) and
[CPU hints](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/cal-if/pmucal_powermode.c) specify the
transition conditions, mask order and early-wake checks.
The SLC monitor exit table repeats its 548 save entries inline. The
driver performs one ordered restore from the retained image, excluding
read-only samples from the writes.

## Verification

[T1 properties](tests/) cover CPU slots and power mode encoding.
[T2 model tests](tests/) cover domain transitions and system sleep.
[T3 Kani proofs](src/proofs.rs) cover service selection, domain IDs,
protected hint readback and the earliest CPU idle deadline.

| Component | Evidence |
| --- | --- |
| Domain control | All 26 handoffs and power cycles, real PMU provider with modeled monitor, lost register contents, trusted rejection, missing bank, cancellation, lost replies, dropped requests and timed power/PLL stalls |
| System control | All four modes and both wake outcomes, interruption on the final save or restore word, interrupted interrupt acknowledgement, conditional cluster state, 99 initialization writes, 50 MHz serial clock restored through the CMU driver |
| CPU PM | PSCI entry, expired votes, dropped hints, lost cancellation reads, unlatched wake enables, independent first wake, online changes, activity blockers, an idle hold across cancellation before and after ACPM changes a clock, missing clock banks, ACPM counter wrap and rejection during resume |
| Fields | Property checks for firmware indices and CPU slots. Kani for the CAL identifier, slot bounds, mode selection, TZPC frame, PMU hint readback and peer deadline checks |
| MMIO | 67-point display domain and 66-point sleep removal sweeps and fence/sync audits |

The main control futures measure 656 bytes for domain transitions and
632 bytes for CAL resume on debug x86-64. The full system abort and
resume futures measure 752 and 784 bytes with the test adapters. Criterion compiles power ID and
CPU slot lookups. The WASI example cycles a display power island.

## Known gaps

The host supplies dependency policy, busy votes, CPU context save,
firmware transport, wake dispatch and reset escalation.
The supported system sequences are SICD, STOP, SLEEP and SLEEP_SLCMON.
Mode 13 (PCIe retained) has an HSI1 hint but no AP sequence in the
[Zuma calibration table](https://android.googlesource.com/kernel/google-modules/soc/gs/+/3045cdcfebf91dc1d3bb3170967d23169d3b65af/drivers/soc/google/cal-if/zuma/flexpmu_cal_system_zuma.h).
Selecting it returns an unsupported-mode error.
No physical hardware testing.
