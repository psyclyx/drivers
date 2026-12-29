# halos-google-cpm

## Scope

Coordinate one conventional buck charger and a protected direct
converter on wired and inductive supplies. Implements source selection,
demand and pack hysteresis, direct handoffs, charge completion, staged
taper, multi-output cooling and overcurrent warning backoff. The
[Google BMS sources](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/.bms)
are `google_cpm.c`, `google_dc_pps.c` and `ln8411_gbms_pps.c`.

## Layout and ownership

* `limits` translates pack demand to a programmable envelope clipped
  by source, cable, system and thermal ceilings. The battery current cap
  divided by the conversion ratio bounds the negotiated input current.
  Charger and supply quantities use microvolts, microamps and microwatts.
* `throttle` tracks warning windows and qualified taper steps.
  `Controller::cooler` implements `thermal::Cooling` on the hardware
  binding. Zero releases the vote. Each intermediate row has separate
  buck, converter and input limits for each source. The last level
  inhibits charging. Only a successful worker call acknowledges a vote.
* `ctrl` owns timers, source selection and obligations that survive
  cancellation. State of charge uses basis points. The battery
  temperature window includes the low bound and excludes the high.
  Discovery retains a qualified fixed supply while waiting on the host.
* `hardware` borrows `charger::Buck`, `Pump` and `Source` providers for
  one worker operation. It isolates the main path, prepares converter
  protection, requests and checks the preset, enables the direct path
  and starts conversion. Every subsequent adjustment must be accepted
  exactly. Stopping reverses the sequence before returning to buck.

## Integrating

1. Validate the battery model and limits externally. Program hardware
   trips and thresholds before binding. Start with an isolated converter.
   Attach `Hardware` to an initialized primary charger, converter and
   qualified supplies. A common bus can be used directly. For multiple
   buses each `charger::Projection` selects one from a shared context.
   Pass the input to `start` if receiver power must be retained.
2. Provide a fresh gauge sample and both physical attachment states on
   every `service` call. Specify the agreed fixed point per input and
   the host's authorized converter target. Leave the programmable
   provider unbound until discovery or authorization has succeeded.
   Keep its fallback constant. A ready USB programmable source wins
   over a ready receiver. When neither is ready, USB wins discovery.
   A missed discovery deadline holds the primary path until the request
   is withdrawn or the input changes.
3. Replace the worker alarm with `Update::next` and observe earlier
   device-specific IRQ, PPS refresh and watchdog deadlines. The clock
   must include suspend. Report each disconnect before any reattach.
   Forward warning counts with `Controller::warn`. Apply a thermal vote
   with `controller.cooler(request).cool(&mut hardware, &hal, level)`.
   A changed converter target requires a verified stop and handoff.
4. Use `Intent::Taper` for a qualified transition to the primary path.
   Use `Intent::Release` for an orderly ramp on a healthy source, with
   fresh pack readings and unchanged source limits through idle.
   `stop` disables the converter immediately and restores fixed mode.
   Conversion completion latches until disconnect or explicit recharge.
5. On a fault use `cutoff` to isolate both loads without waiting for a
   negotiation. A failed or cancelled change leaves `Controller::pending`
   intact. Retain physical isolation until `recover` succeeds. If a
   source could be programmable, independently verify its fixed contract
   or physical disconnect. A bus loss requires external isolation.

`tests/devices.rs` binds MAX77759 TCPCI and PD PPS, MAX77779 charger,
gauge and SGPIO, LN8411 conversion and RA9530 receiver calibration.
The COP test follows a warning through both MAX77779 interrupt levels,
then checks the programmed charge current after each derating window
and after recovery. The receiver and gauge can have overlapping addresses on different
buses. The controller has no firmware, wiring or battery profile data.

## Pack observations and temperature protection

* For multi-step charging, select a qualified `battery::Table`. The
  current cells are percentages of pack capacity per hour. Pass the
  battery's effective mAh and equivalent full cycles to `MultiStep::new`.
  Optional `Aging::capacity` derives mAh from the reference fade curve,
  cycle thresholds and gauge feedback. Replace the table state on a
  pack, capacity or cycle group change.
* Start each worker call with fresh, independently authorized limits on
  both inputs. Pair a `Reading` with charger type, direct mode and voltage
  in `battery::Feedback`. Call `MultiStep::apply` to lower both goals.
  Forward `Vote::topoff_ma` separately to the primary charger, such as
  `max77779::paths::Router::topoff`. Honor the earlier of the battery
  interval and all device deadlines. The last tier can be used to
  request taper. A repeated sample at the same timestamp reuses the vote.
* When enabled, apply `battery::defender::Defender` next. It takes the
  averaged voltage, displayed capacity and host pause state for the
  same reading. A hold uses the fixed supply in buck mode without battery
  charging. Above the discharge threshold the worker disables both paths.
  Forward `suspend_input` to any upstream power owner. Keep the defender
  across disconnect, report both inputs absent and continue sampling by
  the returned deadline. Reset the multi-step controller on disconnect.
* Call `Hardware::service` with the resulting request. If a prerequisite
  fails, isolate the paths via `Hardware::cutoff` and resolve the fault
  before resuming. The pack policy does not replace hardware temperature,
  voltage and current protection or gauge validation.

The reference implementations are
[google_bms.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/google_bms.c),
[google_battery.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/google_battery.c)
and [google_charger.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/google_charger.c).
The code rejects malformed tables, unrepresentable charge rates and an
exhausted extrapolated capacity curve. A disabled tail of a row cannot
advance into the next temperature band.

## Battery telemetry

The optional `battery::sensors` module consumes fresh measurements
from the selected pack. `Filter` retains five readings in tenths of
a degree Celsius and averages the middle three. `VirtualTemperature`
uses the raw or filtered reading and the average current in microamps.
Supply the pack's self-heating coefficient in millidegrees per ampere
squared. Use this estimate only for thermal reporting. Keep the actual
cell reading for charger protection.

`MorePower` implements the MDIS demand indication. Supply the current
vote, rest policy, displayed capacity, elected cooling level, adapter
rating and the maximum time ratio. Zero demand and missing estimates
cannot request more power. Use `hda` with the elected HDA vote. These
indications do not modify hardware ceilings.

For the bounded [capacity health index](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/google_battery.c#L4736),
pass the gauge's design capacity in µAh and the signed nominal loss from
[pack history](../max77779/) to `battery::health::Profile::report`. Supply
the pack's rated mAh, whole cycles, status thresholds and ten lower and
upper capacity limits. The first knot applies through 100 cycles. The
last segment continues past 1,000 cycles. An extrapolation outside the
valid pack bounds returns an error. The result preserves the gauge and
pack percentage rounding stages, caps the reported index at 100% and
distinguishes learning from scheduled recalibration. This telemetry
does not change charge limits.

For the software [time-to-full estimator](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/.bms/google_ttf.c)
supply the pack's reference capacity and inclusive time breakpoints
to `battery::ttf::Reference`. Keep one `History` for that pack and
profile. Begin a new `Session`, `Adapter` and per-tier `Activity`
values at each attachment.

1. Feed successful observations to `Session::record` with SOC in
   basis points, elapsed seconds and cumulative mAh. Pass charging
   intervals to `Activity::push` in milliamps. Call `Adapter::observe`
   on new ratings. The estimator keeps the peak rating across taper.
   Continue negotiating power against the current contract.
2. Use `MultiStep::prediction` with the current band, tier and input.
   Give `History::estimate` the actual SOC and the reporting target in
   basis points. For example, a gauge displaying the nearest percent
   first reports full at 9,950. Select rest deadlines, reporting
   suppression and the hardware gauge fallback in the caller.
3. After qualifying a completed session, call `History::learn` once
   with the active tiers. Elapsed time and charge updates exclude the
   partial endpoints and remain within the reference tolerance.

An external comparison against the compiled battery routines matched
1,048,576 virtual sensor updates, 262,144 time and ratio predictions
across percent boundaries, and 827,392 pairs of learned times and
charges. For endpoints inside the same percent interval, Linux adds
the remaining part of the first interval and the start of the last
one. This counts an extra interval. The Rust path integrates just the
distance between the endpoints, checked independently on 32,768 pairs.

## Verification

| Component | Tier | Coverage |
| --- | --- | --- |
| Limits and recovery | T1, T3 | Nine Kani harnesses plus randomized bounds, demand and derating |
| Handoffs and alarms | T2 | Four-device action checker, every cancellation boundary and four provider failure kinds |
| Pack policy | T1, T2, T3 | Tier selection, correction, aging, recharge hysteresis, MAX77779 register checks and 15 interrupted direct-to-system operations |
| Reporting | T1, T2, T3 | Gauge data, bounded capacity health, current correction, adapter rating, power demand, learned times and partial charge intervals |
| Physical buses | T2 | Shared and split bus tests, USI fence and sync audit, all 6,971 removal points per path |

64 native tests and 17 Kani harnesses. Debug x86-64 future sizes over the wired
USI path in bytes are 1728 for start, 3336 for service, 3368 for cooling,
1664 for recovery and 2424 for stop. The WASI demo completes a wired
charge and contract return. Criterion compiles the eligibility bench.

## Known gaps

The host selects APDOs, verifies cable ratings and source identity,
authenticates charging accessories, arbitrates reverse power, owns
charging schedules and supplies qualified profiles. Models use
synthetic pack observations and deterministic port responses. Analog
settling, thermal behavior and silicon protection limits need bench
validation. No physical hardware testing or QEMU device model.
