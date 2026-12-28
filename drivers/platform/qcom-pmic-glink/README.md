# pure-qcom-pmic-glink

## Scope

Client of the charger firmware that Qualcomm phones run on the ADSP or
SoCCP. It covers the battery manager, the Oplus property extension with
PPS and UFCS direct charging, the UCSI mailbox, DisplayPort alternate mode
notices, the charger ADC and the charger log. The OnePlus 15 reaches the
firmware over `PMIC_RTR_SOCCP_APPS` and `PMIC_LOGS_SOCCP_APPS`.

| Source | Covered |
| --- | --- |
| Linux `drivers/soc/qcom/pmic_glink.c`, Qualcomm `qti_pmic_glink.c` | Header, owner dispatch, send retry, loss and restart |
| Linux `drivers/power/supply/qcom_battmgr.c` | Property get and set, notifications |
| Linux `drivers/usb/typec/ucsi/ucsi_glink.c` | Mailbox read, write and notification for both sizes |
| Linux `drivers/soc/qcom/pmic_glink_altmode.c`, Qualcomm `altmode-glink.c` | Enable, notices, acknowledgement |
| Qualcomm `qti-glink-adc.c`, `charger-ulog-glink.c` | Conversion, log pages, log level |
| Oplus `oplus_hal_adsp.c`, `oplus_pmic_glink_id.h` | SoCCP properties, snapshot, VOOC status, `oplus_chg_adsp_ufcs_*`, `oplus_chg_set_pps_config`, `oplus_adsp_pps_mos_ctrl` |
| Oplus `ufcs_msg.h` | Output modes and source information |

The sources are in the OnePlus kernel release for SM8850. No vendor text
is copied.

## Layout and ownership

| Module | Contents |
| --- | --- |
| [`wire`](src/wire.rs), [`props`](src/props.rs) | Framing, operations and property numbers |
| [`link`](src/link.rs) | `Controller`, the only receiver of a channel, and the `Client` lease |
| [`events`](src/events.rs) | Latched notifications, VOOC status, alternate mode notices |
| [`services`](src/services.rs) | `ucsi::Mailbox`, alternate modes, ADC, log |
| [`charge`](src/charge.rs) | `Charger`, checked setpoints of the buck path |
| [`fast`](src/fast.rs) | `Session`, direct charging over PPS or UFCS |
| [`protect`](src/protect.rs) | Battery limits and the reasons to stop |

The caller owns receive storage, charge curves and every electrical and
thermal limit. The firmware owns the PMIC, charge pump and adapter PHY.

## Safety

- Setpoints outside the caller limits or the adapter's own objects are
  refused before any message is sent.
- `Client::write_hint` accepts only properties that cannot change a power
  path. Everything else has a checked function or is not offered.
- `Session::connect` closes the path only after battery voltage, current,
  temperature, plug state and adapter output all pass.
- `Session::check` opens the path when a value is out of range, missing,
  implausible or late, when USB is unplugged, on a stop notice, and when
  the switch does not read back closed. `Charger::supervise` does the
  same for the buck path.
- Shutdown opens the path first and reads it back. If that cannot be
  confirmed, it also suspends the input and returns `Fault::Unconfirmed`.
  The caller must then cut power by other means.
- A cancelled call leaves the session in `Phase::Unknown`, where only
  `end` works.

If the remote processor dies, no message can open the path. The caller
must remove the input in hardware, then call `end` after the restart.
Limits are compared with the values that the firmware reports. This crate
has no independent sensor.

## Integration

1. Create a `Controller` per channel with `MAX_MESSAGE` or
   `MAX_LOG_MESSAGE` bytes. Call `start` when the channel opens.
2. Call `enable_notifications` and `enable_altmode` after each start.
3. On each receive interrupt call `pump` until idle. Then run
   `Charger::service`, `ucsi::Opm::poll` and `take_altmode`. Acknowledge
   every alternate mode notice.
4. For direct charging derive `FastLimits` from the cable, pump and
   battery, then use `begin`, `request`, `connect`, periodic `check` and
   `end`. Lower the setpoint in steps smaller than the margins.
5. Give `Protection::max_uv` in the terms of the phone's gauge. The
   sources do not state whether a dual-battery gauge reports a cell or
   the pack.

## Verification

Model-only. No phone or firmware was used.

| Tier | Coverage |
| --- | --- |
| T1 | [Three property tests](tests/safety.rs): garbage traffic, safe readings, accepted setpoints |
| T2 | 21 scenarios in [link](tests/link.rs), [safety](tests/safety.rs) and [audit](tests/audit.rs): every limit, missing answers, stop notices, stuck switch, cancellation, restart, stale responses |
| T3 | Seven [Kani proofs](src/proofs.rs): limits, lost sensor, offers, adapter readings, VOOC events, notification latch, framing |

Removal is swept over all 90 channel accesses of a PPS session, 109 of a
UFCS session, and 276 register accesses with the real GLINK, SMEM and IPCC
drivers underneath, where the fence and DMA audits are clean. Debug x86-64
futures: `get` 520 bytes, `Session::begin` 984, `Session::check` 880, UCSI
start 1520. All are `Send`.

## Known gaps

- Messages carry no transaction number. A late response to a timed-out
  access of the same property can answer the next one if it arrives after
  that request was sent.
- VOOC runs in the firmware. Its curves, connector protection and pump
  control are not visible here beyond the status word.
- UFCS adapter verification, cable e-marker and vendor power information,
  BCC, PD information and the generic host read and write buffers are not
  decoded. Battery authentication is not offered.
- Wireless boost, reverse charging, OTG boost, over-voltage thresholds
  and wireless firmware update through the PMIC are not offered.
- The older ADSP property path of Oplus phones is not implemented, nor is
  the `ITERM` first property numbering.
- Charge curves, thermal levels, cable impedance and protocol arbitration
  are policy and stay with the caller.
