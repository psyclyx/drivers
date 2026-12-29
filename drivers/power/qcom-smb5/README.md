# halos-qcom-smb5

## Scope and layout

PM7250B and PM8150B charger, Type-C, USB and DC inputs over SPMI.
The register and parameter tables follow the
[Qualcomm power drivers](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom).
The host identifies the PMIC, supplies all seven pages and authorizes
the pack, source, current limits, thermistors, GPIOs and topology.

| Layer | Linux sources | Coverage |
| --- | --- | --- |
| `ctrl`, `wire` | `qpnp-smb5.c`, `smb5-reg.h` | Firmware handoff, FCC, FV, ADC termination, inhibit, recharge, safety timer, status, frequency and watchdog |
| `input` | `smb5-lib.c`, `smb5-lib.h`, `smb5_init_hw` | APSD, floating ports, USB51, high-current and DC inputs, collapse filters, PD allowance, OTG, AICL thresholds and result |
| `sdam` | `smb5-iio.c`, `smb5_parse_sdam`, `typec_src_removal` | Retained QC detection result and settled USB voltage |
| `sweep` | `qpnp-smb5.c`, `oplus_chg_set_input_current` | Five-volt DCP load steps, droop fallback and automatic limit restoration |
| `oplus` | [oplus_charger.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/oplus/oplus_charger.c) | Pack temperature bands, phase changes, voltage and workload derating, software termination, recharge and parallel charger requests |
| `typec`, `policy` | `smb5_configure_typec`, `smblib_set_prop_pd_active` | CC, Rp, VCONN, water, role swaps, PPS and PD adapter control |
| `secondary` | `smblib_select_sec_charger_locked`, `smb1398-charger.c` | SMB_EN override, STAT or CP selection, break before make, input and pack budgets, gauge shunt, checks and return |
| `qc` | `smblib_dp_dm`, `smb5_usbin_uv_irq_handler` | QC2 fixed and QC3 pulsed operation, manual detection, bus voltage confirmation, collapse and release |
| `regulation` | `smb5_configure_mitigation`, `smblib_soft_jeita_arb_wa` | Die, skin, connector and charger sensing, pull-ups, hard and soft JEITA with hysteresis, aggregate thermal vote |
| `connector` | `oplus_ccdetect_work`, `oplus_usbtemp_monitor_main`, `smblib_rsbux_low` | Debounced CC detect, dual connector sensors, port cutoff, SBU leakage testing and optional discharge |
| `feedback` | `smb5-iio.c`, `smb5_high_duty_cycle_irq_handler`, `smblib_chg_termination_work` | Charge done, current limitation, secondary state, SOC threshold, qualified recharge and post-termination input protection |

## Handoff and power paths

1. Use `start` and `gate` for a read-only handoff. Reconcile firmware
   ownership of each external charger and output before programming.
   Serve interrupts through the arbiter, then read `events` and `status`
   on the serialized charger worker. Forward high duty cycle events to
   `high_duty_irq` and schedule unmasking at the returned deadline.
2. Prepare the input paths if needed and program `thermal` before
   installing a charge profile. Use `configure`
   for one pack setting or `regulate` for calibrated JEITA thresholds,
   current and voltage changes on temperature events. Programming lowers
   SMB_EN, disables charging and verifies the programmed fields. After a
   partial update recover through `stop` and `start`. Keep the watchdog
   serviced during suspend or transfer ownership to another power manager.
3. Select the Type-C role and input. Reserve D+ and D− for APSD or QC
   only while the USB controller and PHY have released them. Use
   `enable` after external source, pack and thermal approval. Check
   `feedback` before a gauge-requested SOC change or `force_recharge`.
   `governor` binds an ordered table of aggregate charge-current limits
   to `thermal::Cooling`. The final level shuts charging down.
4. Before changing input or primary budgets return any secondary grant.
   Release QC or PD separately. `stop` inhibits SMB_EN, charging,
   VCONN and boost, leaving the system battery path powered.

`force_recharge` requires an enabled, terminated cycle. It disables
charging and measures the [Linux 50 ms hold](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom/smb5-iio.c#L492-L499)
from confirmed disable. On interruption, drain the adapter and retain
the same controller and monotonic clock. Check `recharge_pending`.
The next authorized `enable(true)` finishes the hold even after a
stop and reconfiguration. A lost disable response requires a fresh
inhibit and full hold. An unexpected enable at expiry triggers another
inhibit and a readback error. The caller decides when to retry.

### Input setup and legacy cable recovery

For a cable already present at boot, quiesce USB and PD, suspend the
input and turn off charging, VCONN and boost. `reset_legacy` checks
the legacy indication and disables CC if necessary. Reapply an
authorized `role` after the check. The controller enforces the
[50 ms legacy reset interval](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom/qpnp-smb5.c#L2998-L3021)
from verified disable. The same interval applies on detached
`typec` setup when the legacy indication is latched. After an
interruption drain the transport, retain the controller and clock,
check `legacy_pending` and retry the authorized role. A protection
trip cuts off outputs before waiting to present Rd.

On a detached port call `typec` with `Role::Disabled`, then
`input_setup`, then `role`. The setup inhibits the external gate and
withdraws the pack profile. Select the floating-input response and
optionally a DC startup ceiling. The PMIC uses a 300 ms data contact
timeout. `Conditioning::Oplus` selects the
[vendor collapse, glitch and resume settings](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom/qpnp-smb5.c#L3754-L3783).
It preserves the AICL enable, high duty control and thermal protections.
For dual-Rp attachments, `accessory` acknowledges the sink comparator and
returns its current advertisement. The port retains accessory status.
For an independently enumerated data port misclassified as floating,
`floating_sdp` corrects the result while USB is suspended. It rejects
existing inhibit and suspend policies. Restore the selected policy on
detach and requalify each new attachment.

If firmware provides a dedicated charger SDAM page, bind it with
`qpnp::monitor::Sdam::probe_typed` and `sdam::Storage::new`. The gauge
uses a different page with overlapping offsets. `sample` checks status
around the little-endian ADC read. The
[1038 µV step](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom/smb5-iio.c#L135-L153)
applies to the retained result. Continue to use live ADC measurements
for source qualification. Quiesce other writers before `clear` at
takeover and detach. Retry a failed or interrupted clear before sampling.

### Post-termination monitoring

The [Linux charge termination workaround](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/power/supply/qcom/smb5-lib.c#L8295-L8441)
addresses additional charge in supplemental mode after termination.
Opt in with `set_termination_guard(Some(policy))`. The Linux preset
waits five minutes before establishing a reference from a fresh gauge
counter. It checks for a rising voltage above float and relative counter
growth above 0.75%, rechecking after one minute on overshoot. Below
0.5% growth the input votes clear. A learned capacity change or a jump
above one SOC percentage point resets the counter reference.

Stop any secondary and call `monitor_termination` after state changes,
on disconnect and at each returned deadline. Supply the real SOC,
continuous counter, learned capacity and pack voltages. Keep the worker
and same timebase across suspend. The guard votes only to suspend
attached USB and DC inputs. If `termination_vote` reports a pending
cutoff, drain the adapter and retry `finish_termination`. A USB cutoff
withdraws a negotiated QC budget before the first transfer. Then call
`qc::Link::release` to lower the voltage before monitoring again.
Withdrawing a vote leaves both inputs at their existing settings.
Requalify before explicitly setting new limits, including after changes
to the supply or gauge generation.

### USB PD and secondary charging

`policy::Port` implements `charger::pd::Lines` for a packet engine such
as `qcom-pdphy`. Bind a qualified primary budget before attaching the
policy worker. A voltage change suspends USB until PS_RDY. An identical
PPS refresh retains the current AICL window. Under an explicit agreement
use `budget` for the primary share and `primary_charge` with the live PD
port. The latter checks the agreement, PMIC input and CC status again as
it programs the charger. Detach, reset and loss of permission require
`withdraw`, device cleanup and `release` before automatic detection.

Use `Controller::allocation` to divide the authorized load. The primary
current and float settings, aggregate source and pack limits, thermal
vote, negotiated feed and secondary's quantized plan must all agree.
`policy::Port::secondary` checks the live PD agreement for fixed and
programmable supplies. Use `Controller::secondary` for other supplies.
The temporary `Link` borrows a `charger::secondary::Bus`, `Device` and
`Sense`. These can be a discrete parallel buck with independent CE, or a
primary and satellite pump pair sharing the SMB_EN line, plus a gauge
selecting the parallel shunt. A wireless DC input can feed a system pump.

Run `Link::check` on relevant interrupts and before each device watchdog
deadline. `isolate` lowers the PMIC gate immediately. It cannot switch
an independent CE pin. Complete `Link::stop` even after an alarm, loss of
contract or canceled operation. Rebind the same device, routing and gauge
until the grant is returned. A failed live check also halts the affected
input. Recover both physical devices before enabling either again.

### Dedicated five-volt adapters

After APSD identifies a dedicated charger, call `Controller::qualify`
with a calibrated VBUS channel, a fresh pack sample, an absolute voltage
window and the current budget remaining after all other loads. The
ceiling includes transient tests. For a 1.2 A target Linux tests 1.5 A,
so set both fields to 1.2 A if that is the source's limit. The driver
preserves the AICL enable bit and verifies the final current. Serialize
collapse interrupt processing and keep independent loads fixed. On
collapse, failure or cancellation during a step, finish `stop`, recover
the ADC and reassess the supply before restarting.

### Oplus charging worker

Install hardware mitigation and JEITA with `thermal`. Where applicable,
set the analog taper threshold with `taper_current` before enabling
charging. It rounds down to a 50 mA step without changing the PMIC's
termination source. The software check uses the original setting.

Create one `oplus::Session` per attachment. Every five seconds supply
a fresh `charger::Pack`, VBUS reading, workload and total authorized
`charger::Load`. Use the smaller of the negotiated, measured and
pack-specific limits. Withhold permission for an unauthenticated or
unsafe pack. Keep independent protection interrupts armed. Treat missed
deadlines as loss of authorization.

* On a qualified five-volt DCP, `Session::dedicated` reads feedback,
  verifies the live input, reduces the JEITA plan and rechecks the
  hardware limits before enabling. A higher input needs a new sweep.
* With a negotiated source, supply live `feedback` to `Session::update`.
  Stop or hold both charging paths on `Stop` or `Full`. For PD use
  `budget` and `primary_vote` under the existing contract. For QC
  confirm the measured supply through the link and apply `Target::plan`
  through `regulate` before enabling. A parallel request still requires
  a separate split of the total budget and a grant.
* Resume after six eligible recharge readings. A battery overvoltage
  or time limit persists until physical detachment. Retain the session
  through temporary failures, and finish `stop` after cancellation.

On entering a new band the recovery margin applies only at the crossed
edge. It cannot relax the absolute pack cutoffs. A comparison with the
vendor code across 262,144 temperature and load observations found nine
cases where the kernel extended the warm band beyond its hot limit.
The driver inhibited charging in all nine. Separate runs compared
131,072 input load traces and 786,432 full and recharge decisions.
The in-tree tests use synthetic calibrations.

### Dedicated high-voltage adapters

`Controller::qc` borrows a calibrated `adc::Voltage` channel on the
control bus. After excluding data and PD and confirming a dedicated
adapter, stop charging and use `detect` with the authorized voltage,
current, timing and measurement tolerance. `request` verifies each
level with fresh VBUS measurements and returns a feed. Run `check` on
source changes, periodically and before lending current. `collapse`
reduces the permitted QC2 range on undervoltage. Stop any secondary
before `release`. An interrupted operation retains the session until
release confirms 5 V or physical removal and restores the saved limits.

### Connector safety

`connector::Detect` coalesces CC indication edges. Run `monitor` with
a fresh pack reading and both calibrated thermistors at the qualified
cadence. Repeated samples must confirm a high temperature or excessive
rise on the same probe. The monitor also provides `thermal::Zones`.
A trip or invalid conversion cuts the PMIC outputs and latches sink
mode. Use `policy::Port::monitor` during PD, then terminate the packet
session and stop all external sources on a trip. Finish an interrupted
cutoff with `protect`. The latch survives charger reinitialization.

With the port isolated and unpowered, `moisture` measures both SBU
biases and restores the comparator and CC controls. A wet result
requires a later dry scan. Optional `discharge` requires a rated output
and independent voltage measurement. The residual path requires
unplug throughout. Use the isolating mode only with independently
qualified current-limited isolation hardware. Complete `Drain::stop`
after cancellation or a failed cutoff. `recover_connector` requires a
detached cable, verified shutdown and cool samples on both probes. It
leaves charging and the USB input disabled.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Charge authority and limits | Port detection and thermal cutoffs | Ceilings, steps and termination |

123 native tests include proptests, timeout and readback faults, PD
renewal and expiry during programming, hard reset, thermal and leakage
recovery, source collapse and stale grants. The integration tests run
the real PMIC arbiter, ADC5, GPIO, QG, GENI, SDAM, I²C PMIC bridge,
BQ25600, BQ25601D, paired SMB1396 and PD PHY drivers against models.
Eleven removal sweeps audit fences and synchronization across 4,771
MMIO accesses. Eight cancellation sweeps cover 250 parallel transfers,
247 QC transfers, 202 DCP qualification transfers, 96 battery worker
transfers, 198 analog and discharge transfers, 42 input setup transfers,
five SDAM transfers and nine termination transfers. Recharge and legacy
reset tests interrupt the hold,
drop PMIC replies and change the temperature or enable bit before
expiry. Fourteen Kani harnesses cover unit
conversions, CC orientation, load ceilings, budgets, gate exclusivity,
QC steps, thermal cutoffs, cooling and gauge percentages.

| Debug x86-64 Send futures | Bytes in order |
| --- | --- |
| start, configure, enable, force recharge, port, USB, detection | 704, 936, 968, 1040, 664, 936, 752 |
| legacy reset, Type-C setup, input setup, SDP fallback, accessory | 904, 1040, 920, 760, 768 |
| typed SDAM probe, QC sample, QC clear | 640, 840, 920 |
| termination monitor, finish | 936, 816 |
| secondary start, check, stop | 1728, 1672, 1432 |
| DCP qualification, battery update | 1736, 1592 |
| QC detection, request, check, release | 1744, 1656, 1256, 1680 |
| JEITA, connector sampling, SBU, discharge | 1072, 1528, 1760, 1336 |

The Criterion target builds profile, CC and APSD benchmarks. The WASI
example exercises a charge cycle, high duty reporting and shutdown.

## Known gaps

No PMI632, micro USB or VOOC protocol support. The host owns pack
identification and calibration, thermal tables and sampling cadence,
charger selection, fuel-gauge policy and Android integration. The
models do not validate analog margins, thermal behavior, electrical
isolation, charging efficiency or physical battery safety.
