# halos-max77759

## Scope and layout

MAX77759 and MAX77779 USB Type-C controllers over I²C. See
[Google TCPCI drivers in LineageOS](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/usb/typec/tcpm/google).

| Layer | Reference | Coverage |
| --- | --- | --- |
| `wire`, `ctrl` | `google_tcpci_shim.c`, `tcpci_max77759.c`, `bc_max77759.c` | DRP, pin orientation, VCONN, VBUS switching, discharge, FRS, alarms, data switches, sideband routing, BC1.2 |
| `boost` | `check_and_clear_ext_bst`, `ext_bst_ovp_clear_work`, `max77759_process_vsafe0v` | External source cutoff, delayed voltage sampling and safe rearming |
| `aux` | `dp_notification_work_item` | External AUX voltage vote, switch enable and polarity, internal SBU readback |
| `pd` | `process_rx`, `process_tx`, `_max77759_irq_locked` | Hidden TCPCI buffers, RX overflow, resets, BIST and vendor causes |
| `connector` | `max77759_contaminant.c`, `max77779_contaminant.c` | Autonomous detection, CC and SBU ADC samples, comparators and local classification |

Call `start` once powered and `configure` after choosing roles. Route the
level IRQ to a worker that drains `take_irq`. Apply power and cable limits
outside the transport. Use resistance measurements only on a detached,
externally isolated port. Keep it isolated after a failed or interrupted
measurement until the same controller has restored the analog settings
through `stop` or `start`.

## Controller binding and charging

After supplying the TCPCI target address, `start` probes the silicon
product and revision. Debounce `Status::attachment`, apply the terminations
and orientation, then use `policy::Link` with `charger::pd::Port`. The
link carries simultaneous TX and RX, reports BC and other IRQ changes,
and updates the sink disconnect threshold when the negotiated voltage
changes. Select automatic discharge separately. The host owns physical
VBUS and VCONN switching, lane isolation and voltage verification.
Keep only the active contact biased through `attached_role` on a PR_SWAP.

`charging::Detector` coordinates USB and BC1.2, retries contact detection,
drives the charging-port D+ pulse and tracks host enumeration. A lost
enumeration or precharge alert requires explicit authorization before
using a dedicated-charger budget. Supply a separate cap for the cable
and port. Restart both controller and detector after an interrupted
switch operation. A cancelled pulse is released by `stop` or `start`.
`charging::Connector` implements `charger::Gate` using the TCPCI,
optional external inlet line and a host inhibit callback. Serialize it
with PD and detector operations.

The local moisture classifier needs only the controller. A different
MAX77759 PMIC target can optionally classify raw CC and SBU samples
through `maxq::Mailbox`, following `max77759_maxq.c`. Bind that target
only when the companion and firmware service are known to be present.
Use a dedicated, freshly drained MAXQ completion IRQ. Keep the port
isolated on an error, timeout or inconclusive reading. A timeout retains
the request until the completion is consumed. An interrupted strobe or
bad response requires resetting the external service before rebinding.

## External boost

For a source gated by `EXT_BST_EN`, use `Controller::with_boost_protection`
with `boost::Config::linux(clear_mv)`. The host supplies the trip threshold
in mV. `start` samples the inherited output and enables comparator alerts.
Use `boost` or the controller's `gpio::Output` implementation to drive the
switch. A trip requires an enabled output, `SRC_HI_VOLT` and a measured
voltage strictly above the limit. The driver verifies the switch is open
before acknowledging an alert. `status` still reports the physical voltage.

Inspect `boost_state` after starting and servicing the worker, including
after an interrupted operation. At `Recheck(at)`, run `take_irq` again
at that deadline even if the line is quiet. This gives the ADC one
more chance to settle. The worker never sleeps waiting for the sample.
On `Clearing`, the output is uncertain. Remove the upstream drive, repair
the bus and retry `take_irq` or `start`. On `Tripped`, the output is off.
Withdraw the route with `Router::stop` when using the MAX77779 charger.
Treat either state as a source loss. `policy::Link` reports loss unless
a higher-priority event is present. The inhibit survives controller
restart. Once the host has stopped the route, `rearm_boost` requires
a fresh VSafe0V reading and a disabled source before accepting a new
request. The host still owns independent hardware protection, upstream
supply shutdown and policy.

## DisplayPort sidebands

Provide one `aux::Mux` per port. Its `bind` method borrows optional
outputs on the TCPCI bus and a `regulator::Level` provider with its own
transport. Select the level from the electrical requirements of the
connector and switch. Use `Config::internal` and an empty pin provider
when no external controls are present. Supply a `regulator::Manager`
port when a lower USB vote must survive a DP disconnect.

Stop the display link before acting on `charger::alt::Action::Isolate`.
Call `isolate` to confirm the internal path has opened, turn off the
external switch and release the supply vote. On `Action::Display`,
`enable` checks CC orientation before voting and again before connecting
the SBU pins. Only then start AUX transfers. After cancellation, recover
any pending shared supply transaction and retry isolation. If the TCPC
is gone, confirm reset or removal before `release_removed`. Keep direct
SBU writes, connector diagnostics and debug serial control serialized
with this worker.

## Verification

Forty-four tests and eight Kani harnesses. T1 and T3 cover thresholds, current,
orientation, ADC conversion, priority, framing, AUX controls and companion replies.
T2 uses `halos-max77759-model` for both revisions, role and protection
interlocks, negotiated fixed and PPS contracts, collision handling,
contact retries, charging pulses, thermal isolation, moisture and MAXQ,
interrupted ADC recovery, buffer counts, overflow, resets and timeouts.
AUX tests interrupt each of 22 I²C, GPIO and supply operations across
connect and disconnect, reconcile votes and detect stale switch writes.
Boost tests cover the comparator and ADC independently, all seven
interrupt cancellation boundaries, stale deadlines, a dropped switch
write and restart with an inherited source. Five removal sweeps cover
5,203 MMIO accesses through the USI adapter with fence and sync audits.
Debug x86-64 Send futures measure 1,040 bytes for start, 808 for orient,
792 for status, 1,120 for connector measurement, 920 for AUX enable
with a fixed supply, 1,120 for send, 952 for IRQ handling and 784 for
rearming the external boost output. The Criterion
target builds CC and command benchmarks. The WASI example exchanges a
seven-object VDM.

## Known gaps

The platform supplies physical power and thermal limits, external
debounce, switch verification, authorization of debug accessories and
any MAXQ companion reset. The PMIC mailbox supports only connector
classification. No physical calibration or cable compliance tests.
