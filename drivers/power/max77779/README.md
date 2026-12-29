# halos-max77779

## Scope and layout

MAX77779 interface PMIC. Supply one I²C address for each function in
use. Probe the top-level ID first. The caller serializes the targets,
keeps the bus powered and handles parent IRQ masking, battery policy,
persistent storage and selection of power routes.

The [LineageOS battery module](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/.bms)
contains the reference implementation and `max77779_v20240115_regs.h`.

| Layer | Reference files under `.bms/` | Behavior |
| --- | --- | --- |
| `ctrl` | `max77779_pmic{,_irq,_sgpio,_pinctrl}.c` | ID, revision, nested interrupts, eight digital GPIOs, bias and emulated levels |
| `irq` | `max77779_pmic_irq.c`, `max77779_charger.c` | INTB source enumeration, shared charger masks and nested IRQ ownership |
| `ctrl::alarm` | `max77779_fg.c`, `max77779_pmic_irq.c` | ALRM1 hold, live presence, delayed parent rearm and interrupted acknowledgement |
| `wire`, `gauge` | `max77779_fg.c`, `maxfg_common.h` | Signed current and temperature, capacity, SOC, time, QH integration, learned values and alerts |
| `calibration` | `max77779_fg_model.c` | Load and verify the 32-word OCV model and pack settings, firmware quirks, POR and user locks |
| `charger` | `max77779_charger.c` | Wired and wireless input selection, buck, charge current and voltage, watchdog, status and IRQs |
| `termination` | `max77779_chgr_irq`, `max77779_is_full`, `max77779_enable_sw_recharge` | Source notifications, voltage-qualified termination and explicit software recharge |
| `scratch` | `max77779_sp.c` | Paged, word-addressed scratch RAM with byte-range ownership |
| `vimon` | `max77779_vimon.c` | Triggered acquisition, sample IRQ masking and acknowledgement, paged ring, chronological pairs, VIMON power-loop threshold |
| `protection` | `max77779_charger.c` | CHGPROT, overcurrent limits, watchdog, top-off and wireless input regulation |
| `paths` | `max77779_usecase.c`, `max77779_charger.c` | Input selection, USB boost and fast role swap, wireless RX, TX and hold, pogo and direct charge |
| `droop` | [Google BCL](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/google_bcl_core.c), [VDROOP](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/power/mitigation/max77779_vdroop.c) | UVLO and OILO comparators, filtering, VDRP routing, priority, counters and interrupts |
| `firmware`, `journal` | `max77779_fwupdate.c` | Power and version checks, session, staged transfer, CRC, secure status, reset, recovery and persistent update status |
| `adapter`, `inlim` | `max77779_charger.c`, `p9221_charger.c` | Primary handoff, charge ADC, virtual WCIN enable, timed current limit and INLIM IRQ |
| `record`, `health`, `relax` | `max77779_fg_model.c`, `max77779_fg.c`, `maxfg_common.c` | Learned state CRC, aging controls, dynamic relaxation, impedance qualification and CLHI history |

Supply validated battery parameters and sense resistance. Keep the bus
exclusive during paired USR writes. After an interrupted load restore
the locks with `Gauge::secure` and repeat the full programming sequence.
`Sample::pack` reports positive charge current and SOC basis points.
`thermal::Zones` exposes the cached cell temperature. Discard samples
on expiry, removal, POR or a model change. After an interrupted
calibration call `secure` and replay `Gauge::unfinished`. Keep one
`relax::Worker` for the active model. After reset recreate it and
reapply all required shadow settings. Read and store history before
reseeding extrema. Select a model by pack identity before using the
GMSR and MDLV cells in `record::Slot`.

Use `record::Cycles::load` on the pack's two-byte CNHS cell after
checking the pack identity. `refresh` restores the gauge after a model
reset or records an advance. `flush` writes only a newer count and
checks the result. The two devices can use different buses. The cell
stores quarter cycles. `count` and `Sample::cycle_count` round to the
nearest whole cycle. After a dropped gauge operation, call
`Gauge::secure` and retry. Recover the storage provider before retrying
an interrupted flush with the same `Cycles` object. CNHS contains no
checksum or pack identity. After power loss, validate storage before
trusting the value. See the [gauge routines](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/max77779_fg.c).

For [pack history](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/maxfg_common.c#L37),
give `record::history::Log` the first EEPROM byte, number of records,
whole cycles per slot and last verified cycle if known. Use the same
pack and gauge model throughout. Stage `Gauge::history` once per new
whole cycle. Call `Log::flush` before resetting extrema. If a page write
is interrupted, recover the provider and flush the same saved sample.
The 12-byte records have no checksum or cycle ID. Validate the pack and
storage independently after power loss or a cycle-count correction.

`Log::fade` takes the requested number of history records (three in the
vendor default). After the last physical slot, only that slot is replaced
and the read window shrinks. It skips erased records, removes the two
extremes independently from each capacity series when possible and reports
a signed loss. A new pack has zero samples until the first window. A zero
learned full capacity makes the C filter's minimum sentinel ambiguous.
The decoder rejects that record. This check does not use the present SOC.

Start VIMON with a logical trigger mask and 1–64 sample pairs. On a
monitor IRQ check `ready` and run `capture` on the bus worker. The
worker masks and clears the child before reading its frozen window.
If interrupted, repeat the read in full, even if the physical line has
dropped. Process the data, acknowledge the parent and call `arm`. If
interrupted in `Arming`, retry `arm` to preserve an accepted trigger.
`stop` and `start` discard buffered results.

Read `Gauge::alerts` on a gauge interrupt. Handle reset through model
load. Treat presence as a live input. Pass only serviced event bits to
`Controller::ack_gauge`. It holds the gauge's parent source for 500 ms
while the other children continue to run. Program an alarm for the
returned deadline and call `rearm_gauge` with the same gauge. Changes
made via `unmask` during the hold survive rearm. Check for new alerts
and recheck INTB before host unmasking.

On cancellation drain the bus first. If `alarm()` reports
`Interrupted`, recover with `rearm_gauge` to confirm the parent mask,
restore the gauge locks and obtain a new deadline. The worker leaves
any new latches intact. Check pending alerts at expiry even if the
original acknowledgement failed. Finish any pending hold before a
firmware update. A host using the low-level `Gauge::ack` directly
owns the same release delay.

## Power and recovery

Start with the host interrupt masked. `Controller::start` restores the
configured enables and preserves pending events. Use `Config::enabled`
equal to zero to defer forwarding. Configure children, call
`unmask` with the complete set of parent sources, then sample
`pending`. Use `Source::pending` to iterate the returned bits.
If forwarding changes are interrupted in `State::Masking`, drain the
transport and retry `unmask` or `stop` before handling another event.

Use `Charger::set_interrupts` to change a client's enables. The driver
preserves other clients' bits and verifies both mask bytes. Repeat the
same change after interruption. `Charger::interrupts` assigns each
latched bit to one set. Nested consumers take priority over internal
handling. Leave masked and unclaimed bits intact. Acknowledge handled
events at the charger before clearing the parent. Recheck INTB after
each pass and defer persistent events after a bounded number of passes.

Keep one `termination::Completion` per active charger and pack. Supply
the termination voltage in mV. `Completion::linux` uses a 200 mV
release margin. Pass the routed snapshot and a fresh gauge reading in
µV to `on_irq` before acknowledgement. Refresh the supplies named in
the result. A CHGIN or WCIN edge clears the DONE latch even if the
same snapshot reports DONE. Use `full` with live status and voltage.
Reset the latch on pack replacement, reset or loss of the charger.

To restart a terminated cycle explicitly, call `Charger::recharge`
or `Router::recharge` on a configured buck. Each checks for DONE,
cycles the mode through ALL_OFF and rechecks the source and limits
before restoring the original buck mode. A system-only path keeps
battery charging disabled. After an interrupted mode change recover
the adapter, stop the charger or router, reset the latch and rebuild
the power path before retrying.

Use `Controller::configure` with `Direction::Input` and `Bias::Up`
for pulled-up open-drain inputs. Configure the output levels and
polarity separately. The PMIC uses zero-based SGPIO indexes. The driver
verifies both pull registers and the function bits. Reconfigure any pin
listed by `gpio_incomplete` after an error or cancellation.

For level interrupts the hardware latches the corresponding rising or
falling edge. `pending` and `gpio_pending` also sample configured levels
to catch lines already asserted when armed. Poll immediately after pin
setup or unmasking. Keep the host line masked and drain the peripheral
before `gpio_ack`, then acknowledge the SGPIO parent with `ack`.
An active level retains its latch. Recheck while the source is asserted,
using a bounded worker and deferring a persistent fault. The host owns
wake routing, IRQ synchronization and parent interrupt completion. The
wireless integration uses a level-low receiver IRQ and a both-edge
detector. Its two I²C buses can use overlapping target addresses.

Configure detectors and overcurrent protection before applying power.
Mask the parent during detector changes and while taking a snapshot.
`Controller::take_droop` keeps all enabled warnings and reads each
affected counter at most once. If interrupted, use `held_droop` for
immediate mitigation and retry the same call. `Count::Uncertain` means
the transfer could have cleared that counter. A subsequent read cannot
reconstruct its value. Apply the returned warnings and acknowledge the
parent. Check `Batch::pending` and the parent again for new events.
Recheck the physical line or `Status::overload` for release.
Recover an interrupted protected write with `secure`, then repeat the
configuration. Protection covers writes to the charger, independent of
the gauge locks.

Transfer the charger to `paths::Router` for mixed paths. Bind external
switches to caller-provided `gpio::Line` values. A `gpio::output::Pair`
can combine SGPIO with a separate TCPC output. Check the negotiated
limits and the state of external pumps before changing routes. After
a cancelled transition or a lost adapter, restore access and call
`Router::stop` before retrying. The caller owns policy and fault
handling if an external line or supply fails.

For a receiver that expects a charge-disable notification, opt in
with `paths::Config::with_charge_disable_notification`. A wireless
system buck then caps WCIN at 200 mA, preserving lower source limits.
`Router::route` reports this effective limit. Pass the authorized
contract again when enabling charge. The vote does not apply to wired,
charging or direct paths.

`adapter::Primary` implements `charger::Buck`. Supply the expected COP
configuration and choose internal bypass or an external reverse path.
Use `Isolate` to keep a wireless controller powered while the charge
paths are off. The external converter regulates current in direct
mode. The primary checks COP, charge fields, input validity and mode
and services the watchdog. Call `Off` for emergency isolation. On
external GPIO faults verify physical isolation before reconnecting.

For soft current limiting bind `inlim::Window::port` to the active
wireless buck. Its enable GPIO can be driven by `ra9530`. Call
`service` on INLIM interrupts and at `Window::next`. The worker owns
the INLIM latch and mask until disabled. The minimum active WCIN
setting is 100 mA. Disabling releases the vote and leaves the last
setting until the caller reapplies a negotiated limit. Disable the
worker before changing the contract or moving to another input. If
`Window::needs_rearm` is set, drain the bus and retry `service` with
the current pending bits. This completes a missed mask update without
repeating a committed vote before the next sample deadline.

Use `firmware::Updater` only in a maintenance window with a trusted,
compatible image and uninterrupted external power. Exclude every
other PMIC client. Retain the controller across cancellation and
call `recover` while cleanup is pending. Reload the battery model
and explicitly rearm monitoring and charging after reboot. To journal
the attempt, bind the FGST, FWSF and FWHI cells with `journal::Journal`.
Use `nvmem::Pair` for a pack EEPROM and a scratchpad on separate buses.
Begin before transfer and finish after verification. A pending marker
survives cancellation. Check the actual running firmware before
reporting recovery. Failed record publication can be retried without
resending the image.

## Verification

The primary adapter maps `charger::Route::System` to buck mode with
charging disabled. It retains the selected input, programs the minimum
fast-charge threshold and checks the mode and limits after the change.
The router checks the active path before changing the primary top-off
current. A recovery sweep covers all 17 cancellation boundaries in a
wireless buck session. Call `secure` and retry the limit after cancellation.

128 tests and 24 Kani harnesses cover address and threshold encoding,
conversions, image framing, interrupt priority and power limits. Tests
use the I²C targets in `halos-max77779-model` to exercise POR, NAK, lock
restoration, deadlines, capture wrap, simultaneous alarms, failure
during source changes and interruption of firmware transfers. Split-bus
tests pair the RA9530 with SGPIO and the AT24 with scratchpad storage.
Pin configuration is cancelled and retried at all eight I²C boundaries.
An external boost trip through the TCPC opens the source switch. The
test withdraws the cached route with `Router::stop`, verifies the
converter stays off during the inhibit, then rearms at VSafe0V.
Cancelling a route change or shutdown after the switch opens keeps
the converter on for the configured interval (5 ms by default). Retrying
`stop` waits for the remaining time.
The charge tests interrupt all 15 charger and 24 routed recharge
transfers and all three INLIM rearm operations. They cover concurrent
source and DONE events, missed writes and voltage hysteresis.
Gauge servicing covers 16 interrupted I²C completions, 351 ms of
stretched ALRM1, simultaneous charging and a pack replacement.
Droop service covers all nine interruption points, missed configuration
writes and a second trip while the first snapshot is still in progress.
VIMON covers 27 interrupted starts, 17 interrupted window reads and
lost writes to the setup, interrupt and page registers. A T3 proof
bounds each transfer within the 496-word ring and one physical page.
The [cycle tests](tests/cycles.rs) interrupt 16 gauge transfers and five
storage transfers, including a word split across two EEPROM pages.
The 19 removal sweeps use Exynos USI and cover 17,921 MMIO accesses with
fence and sync audits. Debug x86-64 futures over USI measure 784 bytes
for PMIC start, 768 for parent masking, 832 for counter configuration,
760 for a droop snapshot, 792 for charger masking, 768
for a charger IRQ snapshot, 1,032 for gauge acknowledgement, 864 for
rearm, 1,280 for model load, 992 for a sample, 896 for charge
configuration, 864 for enable, 1,432 for a route change, 1,408 for
primary handoff, 1,040 for either recharge path,
952 for a protection check, 1,056 for INLIM and
1,464 for the update protocol. VIMON start takes 872 bytes, capture 896
and arm and stop 816 each. Cycle load, refresh and flush measure
1,080, 984 and 1,304 bytes with USI and AT24. History flush and fade
measure 1,336 and 1,160 bytes with the same buses. Criterion builds conversion and profile benchmarks.
The WASI demo programs a synthetic model and reads the gauge.

## Known gaps

OTP programming, analog pin functions and the internal I²C master
are outside these paths. The caller authenticates images and owns
persistent storage, update eligibility and interrupted session policy. No firmware or battery calibration is included.
The simulator checks digital transactions and recovery. Physical pack,
switch timing and flash behavior still need bench testing.

Scratch regions provide `nvmem::Reader` and `nvmem::Writer`. Byte offsets
are relative to the assigned span. Bit cells can cross page and word boundaries.
