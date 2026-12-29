# halos-wcd937x

## Scope and Linux sources

Qualcomm WCD9370 and WCD9375 codecs with separate SoundWire transmit
and receive peripherals. Hardware sequencing follows
[wcd937x.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd937x/wcd937x.c),
[wcd-clsh.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd-clsh.c),
[wcd937x-mbhc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd937x/wcd937x-mbhc.c),
[wcd-mbhc-v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd-mbhc-v2.c) and
[wcd-mbhc-adc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd-mbhc-adc.c).
Packed calibration uses
[wcd-mbhc-v2.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/asoc/wcd-mbhc-v2.h).
The partial ramp fallback follows upstream
[wcd937x.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/sound/soc/codecs/wcd937x.c).
The register layer follows
[wcd937x-registers.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd937x/wcd937x-registers.h) and
[wcd937x-tables.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/wcd937x/wcd937x-tables.c).

## Layout

- `ctrl`, `io` and `irq` implement reset, probing, process-dependent
  trim, sleep and bandgap control, alert acknowledgment, masks,
  bounded overcurrent recovery and protective shutdown.
- `route` checks PCM parameters and the assignment of each logical
  signal to one enabled transport channel. The caller chooses separate
  full-link schedules for capture and playback.
- `capture` and `bias` manage three analog converters, six digital
  microphones in clock pairs, the button current source and three
  bias supplies. WCD9370 exposes ADC1 and ADC2. External, capture and
  headset requests share supplies. Regulated bias takes precedence
  over pull-up and off. Voltage steps are 50 mV, rounded down.
- `gain` supports live analog gain and power changes without a bank
  switch. Muting the digital source before `output_gain` prevents
  a step at the load. Both headphone channels accept 0 through 20,
  with 20 loudest. The independent earpiece control accepts 0 through
  16, with 0 loudest. Companding owns that field in companded mode.
  Use `adc_gain` for ADC1 through ADC3 and `adc_power` for ADC1 and
  ADC3. ADC2 shares the power field with ADC hold controls. The driver
  verifies writes before committing the new settings.
- `playback` and `supply` manage the two headphone outputs, earpiece,
  auxiliary output, companders, six Class H and AB modes, flyback,
  internal buck and PDM watchdogs.
- `supplies` optionally sequences external regulator clients and holds
  the playback buck across idle intervals until suspend.
- `headset` handles contact polarity, bias ramping, switch and button
  events, ADC classification, moisture, extension cables, swapped
  contact detection and optional 2.7 V threshold microphone tests.
  `Headset::calibrated` checks a borrowed little-endian MBHC v2
  calibration record and applies the comparator voltage and high
  thresholds for zero to eight buttons. ADC, contact and impedance
  settings stay under caller control.
  `impedance` controls adaptive ZDET ramps, QFuse calibration and
  the right-channel shunt test. It restores the detector configuration
  and surge control after measurements.
- The companion model supplies a `soundwire_model::Target`, a reset
  line and scripted raw measurement inputs. Use it with either the
  direct manager or a complete MMIO-backed manager simulation.

## Integrating

Enable static power and clocks before resetting the codec. Set bias
voltages, debounce policy and time bounds in the caller. Use `reset_checked`
for push-pull pins with immediate readback. Other reset outputs use `reset`.
Mute the macros before asserting reset, keep the supplies active and
rebuild the bus schedules after release. Both methods discard previous
link assignments even if interrupted. After a failure or cancellation,
perform a fresh pulse. Use `after_reset` for a completed external pulse
once the reset hold and boot intervals have elapsed.

Enumerate the TX and RX peripherals separately. Bind their logical
numbers with `Controller::start`. All analog register traffic uses TX.

Start and stop each direction as a group. Configure the DSP and macro
paths while muted. Provide the full schedule, including other clients,
and a binding for every active codec signal. `Playback::signals` and
`Capture::signals` derive required channels. Enable the external buck
before playback and keep it powered until `stop_playback` succeeds.

For external supplies, create one `supplies::Supplies` with ordered
`regulator::sequence::Step` votes. Place static rails first and the
on-demand playback buck last. Preserve this order and the underlying
regulator slots through recovery. On SMD RPM, two logical loads may
share one physical regulator. Bind a distinct client slot per load
with `qcom_rpm_regulator::demand::Bank::consumers` and prepare level-one
requests with `regulator::demand::Switch::array`.

1. Borrow a power port and call `power_up` before codec reset. Reborrow
   as needed around other clients of the transport.
2. Use the port's `play` to check routes and acquire the buck. It waits
   for the codec supply delay on first use. `Controller::stop_playback`
   leaves the vote and its settling state intact. The direct
   `Controller::play` method always applies the codec supply delay.
3. Call the power port's `suspend` to withdraw the idle buck without
   disturbing capture or headset detection. Stop the codec before
   `power_down` withdraws all supplies in reverse order.
4. After a failed or interrupted provider call, recover the provider
   and transport first. If `pending` is set, complete the withdrawal
   with `suspend` for the idle playback buck or `power_down` for the
   static prefix. An interrupted analog transition requires hardware
   reset while the supplies remain active.

To generate routes, give `Links::requests` a caller-supplied `Channel`
table, one active signal group and output space for bindings and
`soundwire::Request`s. Change a microphone's target key to select a
different manager channel before planning. Combine the initialized
requests with those of other clients and select the transport table
for the resulting clock. On Qualcomm SWRM use `Clock::layout` and
`Layout::schedule`. Pass the returned schedule and codec bindings
to the driver as `Routes`. Use `Routes::manager` to look up the
manager port and channel bit for an active signal.
Release ADC holds on macro notification. When stopping a direction,
supply a schedule excluding this codec. Mute the source before turning
an output off. On a DSP restart, `emergency_stop` disables the PAs if
the transmit link remains available. Call `offline` to discard both
links, bias demands and headset state without issuing any bus traffic.
On a readable push-pull GPIO, `hold_reset_checked` combines that step
with holding reset through a power collapse. A failed readback leaves
the old links retired. Keep supplies on, restore the hardware and run
a full `reset_checked` pulse before re-enumerating and re-arming the
detector. The [duplex example](../bolero/tests/links.rs) exercises these
steps while a capture buffer remains with the DSP.

Bind the TX and RX managers with `Controller::bind_links` after `start`.
Startup records the TX assignment, and playback also binds RX on first
use. Each link tracks `Bus::assignment` for its own unicast number.
Process hotplug notifications in order. A change in assignment or its
availability invalidates the binding before register traffic.
TX replacement retires the codec. When only RX changed, keep TX available
for `emergency_stop`, then call `offline`. Discard old assignments on
detach or manager replacement and on resets of legacy buses. Keep
manager ownership stable across each control operation.

The SoundWire manager owns interrupt entry. On an implementation alert,
run `Controller::interrupts` on the worker and reschedule if sources are
still pending. Mute before handling a protection alert and pass the
whole snapshot to `protect`. Process snapshots in arrival order on the
controller that created them. The protection and headset handlers each
accept a snapshot once. Reconfiguring the output or detector retires
the associated snapshots. Discard all snapshots when replacing the
controller. Cancellation during acknowledgement leaves `Changing` and
requires mute and reset.

`protect` can rearm an acknowledged transient
headphone overcurrent on a playing output, up to `Config::ocp_retries`
times per side in one session. It checks both edges of the rearm
pulse before reading the pending status. A zero budget, persistent fault,
surge, short circuit or lost PDM clock stops the amplifiers. Keep the
source muted and reset on any failure or `Protection::Stopped`.
On an analog playback readback failure the driver tries to shut down
all PAs. A stuck output does not prevent attempts on the independent
channels while the TX link still responds. Use `emergency_stop` if
that link remains available after an interrupted control transaction.

Pass the same snapshot to `service_jack_irq` for the enabled detector.
Use `service_jack` for separately sampled bits with caller-managed lifetime. Report
debounced external switch changes and schedule follow-up checks for
slow insertions through `report_jack`. Recheck after the caller changes
external ground/microphone wiring. Enable the high-bias test only for
wiring supporting 2.7 V. The driver skips this test while an external
or capture vote holds regulated bias. Turn off playback and hold the
jack stable during an impedance test. Set `Headset::lineout_ohms`
to enable impedance scans on insertion and recheck. A headphone
becomes a line output if both channels exceed that impedance.
Open circuits count as high. Read the last scan with
`Controller::jack_impedance`. Playback inhibits fresh scans.
The normal ramp result has coefficient 2 or 3. A slow ramp can
return coefficient 1 after `Timeouts::partial_reads` observations
within the elapsed bound. Set that count to zero to disable this
fallback.

Use one control worker. Retain the clocks, links, mappings and power
through all waits. After a failed or interrupted transition, mute,
reset both the analog codec and managers and re-enumerate. Stop both
audio directions, disarm headset detection and release external bias
votes before normal shutdown.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Fields and ranges | T1/T3 | Voltage, button, ADC, ZDET, QFuse, variant, calibration and interrupt proofs plus three property tests |
| Power and routes | T2 | Direct managers, all supply modes, simultaneous paths, bias arbitration, protection and reset |
| Detector | T2 | Switch and buttons, moisture, reversed and threshold headsets, extension changes, adaptive ramps, impedance classification and restoration after faults |
| Enumeration and alerts | T2 | Manager reboot with the same unicast number, independent link loss, reuse after reset, detector and playback reconfiguration, cancellation at all 14 acknowledgement operations |
| Physical manager integration | T2 | Two simulated MMIO managers, playback and capture, IRQ handoff, sync and fence audits |
| Live analog settings | T2 | ADC hold and power preservation, all gain indices, both stuck rearm levels, PA readback loss and cancellation at 3 gain and 8 protection transfers |
| Removal | T2 | All 560 TX commands, 9 RX commands and 504 manager MMIO accesses and 401 RPM GLINK and IPCC accesses in the audited sequences |

62 native tests cover the codec and its power providers. Miri covered
manager and codec removal, restart, gain updates and power sequencing.
Fifteen Kani harnesses cover the field, status and
supply checks. The WASI example detects a
simulated headset and measures 800 mV and 64 Ω stereo. Debug x86-64
`Send` futures over the Qualcomm SWR manager use 1040 bytes for startup,
1944 for playback, 1368 for recording, 1200 for detector setup, 2392
for direct jack service, 2464 for `service_jack_irq`, 1544 for
impedance, 1160 for protection, 1000 for interrupt service,
1176 for `output_gain`, 920 each for `adc_gain` and `adc_power`,
and 952 for stop. Both reset futures use 208 bytes
with the model reset line. Adding model RPM LDO votes to the
SWR manager uses 1712 bytes for `power_up` and 1984 for the port's
`play`. Criterion targets route, ADC and impedance arithmetic.
No benchmark measurements.

## Known gaps

No silicon or physical acoustic tests. The model supplies discrete
comparator and ADC readings. It does not predict acoustic performance,
power dissipation, analog tolerances or jack contact bounce. External
regulator policy, DSP route setup, button-to-key translation, connector
switching and optional proprietary acoustic calibration remain with
the caller. No automatic ANC accessory protocol or USB-C switch
driver is included.
