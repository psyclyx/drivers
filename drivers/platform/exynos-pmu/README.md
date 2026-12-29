# halos-exynos-pmu

## Scope and Linux files

Zuma Pro PMU_ALIVE. The direct register window is read-only to this
driver. The kernel implements `smccc::Monitor` using the Samsung SMCCC service.
`Config` supplies the CPU offsets and normal wake-enable words. Supply
the EINT wake policy on each suspend. The caller owns clocks, domain
dependencies, the transition to sleep and the resume sequence.

The [LineageOS SoC drivers](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google)
supply the reference behavior.

| File | Function |
| --- | --- |
| `exynos-pmu-if.c` | CPU power state and PMU update |
| `exynos-pd_el3.c` | Firmware register operations |
| `watchdog/s3c2410_wdt.c` | Counter gates, reset routing and boot causes |
| `exynos-cpupm.c` | System idle enable words and ordering through `cpuidle::exynos::Wake` |
| `exynos-pm.c` | External wake masks and interrupt status |

## Boot reasons

[The Zuma reboot service](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/reset/pixel-zuma-reboot.c)
defines the PMU boot codes and the tagged GBMS scratch record.
Call `record_boot` for the firmware-selected command word. Use
`restart::Mirror` with an assigned NVMEM range for the optional second
copy. Its validity flag is invalidated before replacement and committed
last. The caller chooses which records are required and initiates the
reset separately.

## Protected register windows

The same EL3 register service handles shared display registers in
`display/samsung/cal_common/cal_config.h`. Wrap each participating
DECON sub-block, DQE and DSIM resource in `protected::Window` with
its own physical address, size and a reference to a shared `Route`.
Keep the route stable through each transaction. Switch to protected
mode before the first secure layer and restore direct writes only
after the last layer is confirmed nonsecure. Reads stay local. Word
writes preserve strobe semantics and narrow writes use the firmware's
masked update. An eight-byte register takes two ordered word writes.

`Mmio` has no write result. The host must latch errors in `Route::fail`,
return `Mode::Failed` from then on, and check the latch before committing
the display update. Failed windows discard further writes and return
all ones on reads. Recover the affected blocks before restoring access.

## Retrying monitor calls

First enables and final releases check the selected bit in the read-only
mapping. A failure leaves the previous vote count intact. Retry the same
operation, or call `recover_gate` until `gate_pending` clears to restore
the previous state. This also covers a lost acknowledgement after a
successful write. Keep a single owner across retries. Other users must
hold off on the affected PHY while its state is uncertain.

Suspend and idle check all five wake settings in their respective
programming order. Verification covers the 58 regular ALIVE and FAR_ALIVE
lines and any other requested lines. Unused masked bits may read as zero.
A latched event may recur immediately after status clear. The driver
compares only stable enable words. Retry the entire preparation before
entering sleep if any step fails.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Wake masks and shared register updates | Request routing and power restoration | Protected ranges and register lanes |

After wake, `wake_status` reads both status banks without clearing
either. Use `WakeStatus::system` to separate ordinary system causes from
the EINT aggregators and the internal VGPIO event. On Zuma Pro, sample
the A3 and F1 mailbox service IDs from SHARED_SR0 when bits 5 and 6 in
the second word are set. For external lines use `wake_mask` to get all
three firmware-adjusted masks before pinctrl IRQ dispatch.

Twenty-one tests and six Kani harnesses cover register packing, shared votes,
shared register bounds, alias updates, firmware failure and recovery, wake masks, resume reads, CPU offsets, protected window address
bounds, register lanes and access suppression after errors.
The retry tests inject 64 gate failures across eight gates and ten lost
wake writes across the two programming orders.
The MMIO and monitor model is in `halos-exynos-pmu-model`. Removal
tests include fence and sync audits of 41 PMU accesses and 210 Exynos USI
accesses to MAX77779 storage. The latter reads the target after every
cut point and checks that no torn record is published. PMU operations
are synchronous. The optional scratch save and load futures are 944
and 848 bytes with the USI adapter over ZeroMmio and NopHal on x86-64.
Criterion builds mask and request packing benchmarks. The WASI demo
votes twice for camera PHY power and checks the final release.

## Known gaps

The driver supports the isolation gates listed in `Gate` and regular
EINT wake bits. It also implements `watchdog::Router` for both clusters,
using atomic PMU aliases and readback of the shared words. Other clients can borrow `syscon::Syscon` for their own fields in the
first 16 KiB of PMU_ALIVE. The driver creates bit aliases internally.
Custom-alive IRQs and management
firmware IPC require separate owners. No hardware testing.
