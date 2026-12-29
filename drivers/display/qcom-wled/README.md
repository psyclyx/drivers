# halos-qcom-wled

## Scope and Linux files

PM6150L and PM8150L WLED5 current sinks and boost converter. Follows
[drivers/video/backlight/qcom-spmi-wled.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/video/backlight/qcom-spmi-wled.c).
Implements modulator A and B, 12- and 15-bit level latches, low-current
sample and hold on either side of revision six, CABC input, configurable
boost and string limits, OVP calibration and the timed pre-flash and
flash paths.

## Integration

Pass the control and sink SPMI peripheral IDs and actual electrical
limits. `start` blanks the backlight while configuring. `handoff`
checks the live converter limits, sink routing, modulator, flash timers
including their disable bits
and fault status before adopting firmware brightness. A mismatch returns
an error without writing the device. Use `stop` then `start` to replace
the setup. `Timeouts::LINUX` sets the soft-start delay to 10 ms and
adds 5 ms before re-enabling sample-and-hold at low brightness.
`ovp_events` sets the calibration threshold. WLED5 uses three. The panel driver
selects its own CABC mode. Call `brightness` after panel wake and any
required settling delay. All externally modulated paths use 12 bits.
Mask PMIC IRQs until startup completes. A worker calls `on_irq`
after acknowledging the line in the arbiter. A failed status read
attempts shutdown. A cancelled worker blocks new brightness and flash
requests until `stop`, even if only the initial status read was issued.
Repeated OVP tests each string with feedback selected individually.
A subsequent converter fault disables the module. Stop before gating regulators or restarting
after a cancelled operation. Shutdown retries an interrupted
sample-and-hold restore after disabling the converter.

Flash requires explicit profiles, a supply sample and a caller-approved
current limit. The driver only rounds current down. It arms the hardware
safety timers and limits current to the active strings. The driver verifies
static limits and routing by readback. Each pulse confirms the timer,
sink mask and full-scale current before enabling. Shutdown checks both
enable bits are clear. Sync strobes and actual output current require
hardware verification. The caller owns battery, thermal and
shared-rail policy, including fresh measurements.
Convert a qualified `charger::Battery` with `Battery::try_from`. It
rounds voltage down, discharge load and impedance up, and never adds
charging current to the budget. Reject a missing or expired observation
before arming the pulse.

## Verification and gaps

T1 brightness floors, quantization and supply bounds. T2 SPMI
probe audits and removal across 494 accesses, revision selection,
boot handoff, timer programming, sink removal, loss of all strings,
fault containment and restart. All 26 tests passed natively and under
Miri with four property cases. They include cancellation at 15 low-current
SPMI boundaries. `tests/gauge.rs` measures QG on a
shared arbiter, budgets WLED and camera flash independently and checks
both paths reject the reduced supply after a load step. Four T3 Kani
proofs cover brightness, alarm debounce, pulse timers and gauge units.

Debug x86-64 Send futures over the PMIC arbiter measure 752 bytes for
handoff, 1056 for start, brightness and calibration, 1112 for IRQ service
and 1064 for flash. Criterion builds level and budget calculations. The demo is `qcom_wled_wasm_demo`.

No WLED4 or PM7325B exponential dimming. Models cover programming
and fault behavior. No electrical or thermal validation.
