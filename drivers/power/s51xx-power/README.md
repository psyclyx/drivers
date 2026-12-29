# halos-s51xx-power

Power and PCIe link policy for an external Samsung communications
processor. The owner drives the GPIO sequence, polls modem inputs and
orders bounded work on the clock buffer, PMIC, memory, root port,
PCI function and CPIF clients. Each operation can be interrupted.

The Linux comparison is `radio/samsung/s5400/modem_ctrl_s5100.c`
(`gpio_power_*`, `register_pcie`, `start_*_boot`,
`s5100_power{on,off}_pcie` and the GPIO handlers), `modem_utils.c`
(`mif_gpio_set_value`), `link_device_pcie_iommu.c`
(`cpif_pcie_iommu_enable_regions`) and `cpif_tp_monitor.c`
(`tpmon_calc_rx_speed`). All supplied pins and flags are explicit.

## Integration

1. Select mux and electrical settings. Map `Pins` so logical true
   asserts a signal, including any active-low reset and reset
   acknowledgement. Supply the optional three warm-reset pins together.
   `new` rejects duplicate assignments before I/O. Use `configure` for
   safe directions and initial levels if needed.
2. Give the worker exclusive GPIO access and a provider for `Request`.
   Each callback must have a bounded completion time. Return success
   after the entire request commits. Roll back or reconcile a rejected
   request before retry. On cancellation inspect `pending`, resolve the
   actual provider result with `resolve` and call `resume`. The worker
   preserves hold times, deadlines and committed resources across
   suspension points. `stop` can replace a sequence once all uncertain
   operations have been resolved.
3. Prepare CPIF shared memory and keep all DMA quiescent. In
   `Request::Access(true)` install host grants and IOMMU mappings.
   `memory::Mappings` validates IOVA-sorted, non-overlapping regions and
   uses `iommu::lease::Lease` to retain invalidations across cancellation.
   `revoke` reverses only the committed prefix, checking that the physical
   translations still match. Finish revocation before reinstalling.
   Use `Mappings::remap` to bind IPC and packet buffers to active
   regions by index. It checks the complete physical span, including
   any page offset, and returns the original allocation on failure.
   Supply a prefix-only mapping for a queue with
   separately posted packet pages. Keep memory reserved through every
   flush. `active_domain` lends the ready domain for separately
   mapped receive pages. Retire and flush those pages before revoking
   the static regions. Reapply non-retained grants on `RestoreAccess`.
4. Call `start` then `apply` with `Operation::Rom` to train Gen1 x1
   and assign the function with vectors masked. The root and endpoint
   remain separate owners. After ROM acknowledges its image, use
   `Operation::Boot` to drain and relink for normal service or dump.
   An already awake peer can keep the existing link. For an external
   image transport, skip `Rom` and complete that transfer before `Boot`.
   After the CPIF handshake and assertion of PHONE_ACTIVE, mark the
   modem `online`. An active drop before going online or while moving
   between sleep and wake reports `Fault::Crash` and enters `Crashed`.
   Keep all committed resources until reset or isolation.
5. Mask an input, sample `irq_handle().take_irq`, then deliver the
   sample to `on_irq`. For a GPIO latch acknowledged in a detached
   handler, use `capture` with the pending bit from the selected line.
   It preserves a transient PHONE_ACTIVE drop, even if the line is
   already high again. Rearm at the next handle's physical trigger
   level. On a serialized `gpio::Interrupt` worker, `IrqHandle::mask`
   masks and acknowledges the GPIO and samples it. `IrqHandle::arm`
   configures the opposite level and reports an immediate event if it
   was already present. Deliver that event before rearming. Synchronize
   the parent handler before these calls or any power transition. A runtime sleep
   request goes through `idle` with a sender gate held and a callback
   reporting all pending traffic, including reserved doorbells. To
   wake for new host traffic, use `request_wake` and `Operation::Wake`.
   Verify push-pull output levels are readable before attaching the
   GPIO provider. A host-requested wake holds off system sleep through
   link acknowledgement even on a failed GPIO readback. Retry the
   request or recover the peer. Synchronous samples retire older pin
   snapshots even if the transition is declined. Deliver deferred
   notifications only after link acknowledgement.
6. Feed received byte counts to `Monitor` for a simple link-speed
   request or use `traffic::Meter` and `traffic::Rule` for multiple
   thresholds. Apply speed changes when traffic can pause. `Operation::L1(false)` inhibits
   PCIe L1 substates while latency-sensitive traffic is active.
   `Operation::L1(true)` permits them again. Choose thresholds and
   hold intervals at the host. The request survives runtime sleep and
   link recovery. Set `Flags::NO_L1` for a permanent inhibit. Apply `blocks_suspend` as a host
   suspend hold. When enabled, `voice` can relax the ordinary link
   hold while watching warm reset. Use `Suspend` and `SystemResume`
   around system sleep. On resume, rearm deferred inputs and inspect
   `work`. `Display` can drive AP_ACTIVE for panel-based policy.
7. Mask all vectors and halt traffic before recovery or shutdown. Call
   `lost` for link loss and `Recover` to isolate and restore a function.
   For a modem crash use `Reset` with a cold, warm, dump or retained
   partial reset. Warm acknowledgement timeouts are reported and
   tolerated by default like Linux. Select `REQUIRE_WARM_ACK` for a
   strict handshake. `Shutdown` includes the active-pin grace period
   and optional clock shutdown. `stop` powers down for reuse. Only use
   `release_removed` after external isolation and resource reclamation.

## Throughput monitoring

Feed each received packet to `traffic::Meter::packet` after any RX
coalescing has been split, or use `add` with a known IP protocol and
byte count. Trigger and periodic windows count bytes independently.
Late arrivals suppress stale speed requests without losing statistics.
Pass the same sample to all rules, including queue-based triggers.
Schedule a periodic check at `deadline` while any level is elevated.
A rule raises its target immediately on qualifying traffic and releases
one level per hold, or all levels after sustained inactivity.

Supply a table per resource and trigger. For PCIe, a boolean table
can translate the desired level directly into `Operation::L1`. For
shared IRQ affinity, frequency requests and network queue scheduling,
the host combines overlapping votes and applies the selected setting.
Check `Rule::target` after interrupted provider calls. Its value is a
request, with actual hardware state tracked by the provider. Release
remaining demands with `Rule::reset` before discarding a monitor.

## Verification

Run `scripts/check.sh -p s51xx-power`. The WASI example
`s51xx_power_wasm_demo` performs a cold boot, runtime sleep, host wake
and shutdown.

| Coverage | Evidence |
| --- | --- |
| T0 | `no_std`, unsafe forbidden, clippy, docs, bare metal and WebAssembly builds |
| T1 | Five properties for throughput, protocol counters, queue levels, hysteresis and page windows, four threshold and timing cases, plus a Send test |
| T2 | 48 scenarios including active latch recovery, stale samples, denied output writes and a 294-access Exynos pinctrl removal sweep, S5910 and PMIC transactions, pre-existing PCIe SysMMU pages, static CPIF and dynamic receive mappings in one domain, reset and cancelled-provider recovery |
| Stack | Exynos root port and PCI core, S51xx endpoint and CPIF firmware and IPC handshake, Gen1 x1 to Gen3 x2, D3 sleep, Gen1 x2 wake and directed retrain with runtime L1 control |
| Traffic | A second stack run through inbound PCIe translation and a PCIe SysMMU with disjoint IOVA and AP pages. It transfers ROM and SIT messages, sends data and TCP ACKs on separate uplinks, drains four independent downlink MSI wires, changes L1SS using observed TCP throughput, survives sleep and rejects stale interrupts after a crash and cold boot. Permission snapshots are recaptured after wake and remapping. |
| Power | S5910 and PMIC on a shared GPIO SPMI bus through Exynos pinctrl, target refusal and retry, 4,241 checked MMIO accesses |
| Miri | 31 power, runtime, audit and full-stack tests including the mapped CPIF traffic path |
| T3 | Four Kani harnesses for input polarity, speed and queue thresholds, and region arithmetic |
| Debug futures | On the tested host, 472 bytes for start, 432 for apply, 424 for idle, 352 for resume and 392 for stop |
| Criterion | Throughput and mapping validation, built without timings |

## Scope

The model checks provider ordering and line direction, schedules peer
input transitions and supports fault injection. The host owns firmware
selection, pin assignment, power domains, protection grants, IRQ
dispatch, wake locks and CPU affinity. The driver contains no modem
images or board tables. No live modem or electrical timing measurements
were available.
