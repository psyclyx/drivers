# halos-gs-cm4

CM4 OLED command-mode display controller. Based on
[panel-gs-cm4.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/panels/caimito/panel-gs-cm4.c)
and the shared SLSI ID and reset routines at that revision.

## Integration

Select the DSI virtual channel and silicon revision. Use `Mode::link`
for the host and scanout settings. Pass the panel's idle and TE
variation requirements to the host. For production use `Scan::Variable`
at either 120 or 240 Hz TE, or `Scan::LowPower` for always-on scan.
The Linux fixed-rate table is for factory operation. Budget a higher
transfer rate on the host if its command timers cannot represent a
factory mode directly.

The caller supplies pins, rail providers, transport and the power policy.
For asynchronous regulators `power::Power` takes an array of three
`regulator::Level` votes in VDDI, VCI, VDDD order. Use
`regulator::sequence::Either` for a mix of PMIC and GPIO-gated ports.
The synchronous `power::Supplies` API follows the same delays. Use the
same monotonic clock during cancellation recovery. Complete `pre_disable`
before asserting reset, then `off` before a new power cycle. Both finish
pending settling intervals even if the rail count has already changed.

1. Call `Power::prepare` to select normal voltage and request VDDI and
   VCI. Start the matching DSI host and call `Power::reset`. External
   power managers can call `reset`, `reset_output` or `prepared`.
2. On first use, `identify` reads DA, DB, DC, A1 and the protected
   five-byte SLSI ID. It selects the revision only after a complete
   read. Skip this when supplying a known revision. Call
   `Power::post_enable` for VDDD **before** sending `Controller::enable`.
   This follows `gs_panel_reset_helper` in
   [gs_panel.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/common/gs_panel/gs_panel.c).
   To take over a running display, reconcile the providers and use
   `Power::adopt` and `Controller::adopt` with the known link settings.
3. Update timing, brightness, dimming, HBM and frame insertion through
   `update`. Use `Power::ambient` after entering low-power scan and
   before leaving it. Its optional GPIO selects the VDDD voltage.
   A programmable voltage selector can instead be controlled externally.
   Call `commit` at frame boundaries with the measured refresh rate
   and optional display temperature. Pair `pre_ffc` and `post_ffc` around
   a host lane-rate change. `check` tests the active DCS power-mode bits.
4. Use `Resolution::damage` to round a dirty rectangle to the full
   display width and whole DSC slice rows. Send `Controller::window`
   before configuring the host, display processor and translated source
   crop to match. A mode change restores full addressing. A retained
   `blank` turns off the display without sleep or supply changes.
   Resume the host with the same lane clock before `unblank`.
5. For shutdown call `disable` to blank and enter sleep. Stop the host
   and use `Power::off` to withdraw VDDD, assert reset and release VCI
   and VDDI. For an interrupted operation, quiesce the host, reconcile
   providers, unwind via `Power::off` and restart from reset. It waits
   for any pending reset, ambient, display-off or sleep interval before touching
   rails. External power managers call `settle_power` first. Use the same
   clock as the panel. If the interrupted command was unconfirmed the
   entire interval runs after host recovery.

## Refresh and backlight

`Settings::with_refresh` follows `cm4_update_refresh_ctrl_feat`. A VRR
floor can be set without inserting frames. This includes an explicit
120 Hz request. `Insertion::Off` retains the default one-hertz VRR
floor. Requesting automatic insertion at one hertz selects manual frame
insertion. Drive that path with `insert_frame`. At 60 Hz the hardware
auto table has no corresponding idle step. The Linux fallback is 30 Hz
with changeable TE2 and one hertz otherwise. For 80 Hz use the manual
frequency with insertion disabled. An unsupported automatic request is
rejected. The low-power table has one and ten hertz steps.

Use 12-bit brightness requests. `settings()` preserves the request.
`Settings::dbv` reports the wire value after applying the revision's
minimum normal level or the active AOD bin. Zero selects pixel-off
in normal mode. Entering low-power scan turns off HBM and restores
normal image compensation. Set HBM explicitly according to the
backlight policy. The driver never selects it from brightness alone.

On exit from always-on scan, `update` and `unblank` wait a 30 Hz
frame plus the configured margin before requesting manual 30 Hz.
They wait another frame and margin plus `Timeouts::aod` before
disabling AOD, then one more frame and margin before normal commands.
Cancellation in the first wait preserves the old state. After either
command group, `settle_power` completes the outstanding interval
before reset. Double TE uses the multi-TE width table and omits the
single-TE frequency divider.

- `brightness_at` aligns a change to the supplied compositor timeline
  on double-TE scan. Use the later expected display time and a measured
  frame interval, or zero interval for the nominal cadence. Supply
  timestamps on the same monotonic clock as the DSI host.
- `update_on_te` uses measured TE edges for a change at constant link
  timing. Its callback supplies the latest rising edge on every poll.
  An obsolete edge, a future timestamp or missing TE cannot start a
  transfer. The deadline is `Timeouts::te`. Brightness and HBM changes
  need one more TE after DSI completion. If interrupted then,
  `State::Settling` records the applied settings. Retry `settle` or
  repeat the same request without sending duplicate commands.
- `update` and `brightness` remain available for an externally
  synchronized owner. The display owner serializes changes with
  scanout, link reconfiguration and the TE interrupt consumer.

Timing follows [gs_panel.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/common/gs_panel/gs_panel.c),
[drm_bridge_funcs.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/common/gs_panel/drm_bridge_funcs.c)
and [gs_panel_connector_funcs.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/common/gs_panel/gs_panel_connector_funcs.c).
The driver requires fresh edges after suspension. If TE is lost, read
DCS status with `check` and quiesce the host before power recovery.

## Temperature compensation

The external display owner can pass a measured temperature to `commit`
or use `service_temperature` with a [`thermal::Sensor`](../../../subsys/thermal)
and its short-lived `thermal::Connection`. The latter follows
`gs_panel_normal_mode_work`, `cm4_normal_mode_work`, `cm4_commit_done` and
`cm4_set_self_refresh`. The timer is part of panel state. Use
`Timeouts::normal_work` to change the Linux default of 30 seconds.

- Arrange a callback for `next_temperature` on the host clock. During
  active scan, `ThermalEvent::Active` records only a pending request.
  Send `ThermalEvent::Commit(rate)` once per frame completion. This
  performs DBI and ACL work and takes a fresh reading when due.
- Call `ThermalEvent::SelfRefresh` on entry to self-refresh and on timer
  expiry while idle. It applies only the compensation group. A prior
  active request also runs at this boundary. Missed periods coalesce.
- A failed acquisition returns `ThermalOutcome::Unavailable`. The panel
  retains its last confirmed code and the next interval starts a fresh
  sample. A cancelled acquisition leaves a pending request. Recover the
  sensor before retrying. A DSI error requires panel reset.
- Blanking, low-power scan and reset retire the deadline and confirmed
  code. Recheck the deadline on return to normal scan and after a
  brightness or FFC transition. The first reading in each new normal
  session confirms the DDIC value even if it equals a prior code.

[The integrated test](tests/dsim.rs) uses a calibrated S2MPG15 NTC via
ACPM I²C and sends the gain to the DDIC over DSIM. Sensor selection,
calibration and the external work scheduler belong to the platform.

## Verification and limits

[T1 properties](tests/prop.rs) cover brightness and frame timing.
[T2 model tests](tests/) cover power sequencing and DSI command order.
[T3 Kani proofs](src/proofs.rs) cover revision fields and damage limits.

| Component | Evidence |
| --- | --- |
| Resolution | Both PPS payloads checked against published delay, rate and geometry values |
| [Panel and DSIM](tests/audit.rs) | Register coverage, fence and synchronization checks across all four MMIO windows, removal at all 744 accesses during startup, brightness update, status and shutdown |
| Commands | DSI target enforces unlock, selector, data and relock order, simulated removal at all 63 startup packets and all 137 packets through retained resume |
| Runtime | Panel revisions, TE2 offsets, VRR floors, manual insertion, self-refresh, timeline alignment, delayed or missing TE, brightness, thermal and current limits |
| Power | PMIC votes over ACPM I²C plus Exynos pins and a switched fixed regulator, adoption, failure and cancellation |
| Integration | Double-TE IRQ and DBV synchronization, mode changes, ID, partial addressing, ULPS, retained blank, always-on, clock restart and shutdown with the Exynos DSIM model |
| Thermal | Deferred work, missed intervals, idle servicing, conversion cancellation, invalid samples, power cycling and all eight removal points in a frame commit with compensation |
| Proofs | Eight Kani harnesses check brightness bins and minimum, OPR threshold, revision extraction, command delay, dirty region bounds, temperature codes and timer coalescing |

The 40 tests include three packet removal sweeps. On debug x86-64 with
the target bus, Send futures occupy 520 bytes for reset, 360 for
identification, 984 for enable, 944 for update, 1,072 for update on TE,
1,032 for scheduled brightness, 280 for settling, 744 for blank, 1,040
for unblank, 800 for disable, 632 for commit and 712 for thermal
service with a scalar provider. The WASI example exercises DSC and
automatic idle. Criterion covers TE2 and operating-mode commands.
Tests check packet traffic and modeled timing. Optical calibration,
thermistor calibration and physical TE synchronization remain
hardware integration responsibilities.
