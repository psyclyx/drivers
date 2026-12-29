# halos-lm3644

I²C flash and torch driver for the TI LM3644 and LM3644TT. The caller
supplies separate current limits for each LED, aggregate limits and a
maximum flash duration. No installation data is built into the driver.

## Scope

Independent software torch and flash, externally triggered torch, level
and edge strobes, TX fallback currents, exact hardware timeout selection,
torch ramp, input voltage monitoring and TORCH/TEMP selection. Software
flash completion also has a caller-supplied watchdog. Both status bytes
are retained until consumed.

## Linux files covered and hardware reference

The register map, trigger table, transfer functions, timer and status
semantics follow [TI SNVSA52E, sections 8.3 through 8.6](https://www.ti.com/lit/ds/symlink/lm3644.pdf).
The supplied Linux camera stack exposes a general I²C device via
`lwis_i2c.c`. Linux `drivers/media/i2c/lm3646.c` illustrates the
standby-before-strobe convention. Its silicon-specific brightness
encoding is different.

## Layout and ownership

`wire` holds the chip identification, current and timing codecs, static
field validation and a pure `Plan`. `ctrl` implements bus transactions,
power control, diagnostics and watchdog handling. One owner serializes
all access and loans the I²C bus and any GPIO controller. This target
has no host MMIO, DMA or interrupt handler.

## Integrating

1. Supply an I²C address and `Limits` to `Config::new`. A zero limit can
   exclude a channel. Account for current tolerance, supply capability,
   temperature, pulse duration and duty cycle outside the driver. The
   chip equations return nominal currents. They are not measurements.
2. Set `Settings` for input voltage behavior, boost, temperature and
   ramp. TX fallback is disabled by default. To enable it, supply torch
   currents for every active flash output. The fallback must meet the
   torch budget and stay within the programmed flash current.
3. Call `Controller::new` then `power_on` with the HWEN line and the
   required settling interval. With externally managed HWEN call `start`.
   The driver identifies the part, verifies standby and checks faults.
4. Keep external triggers inactive during configuration. Call `apply`
   with a `Request`. LED currents round down. Flash durations must be
   exactly representable. The driver checks readback and writes ENABLE
   last. For software pulses use `wait_flash` with a bound including
   transfer overhead. For external strobes the caller owns trigger timing
   and the decision to re-arm. Inspect `status` and `take_flags`.
5. Call `off` before changing modes and `stop` before releasing the bus.
   After cancellation or a fault, disarm the output and call `start`
   again. An external trigger can remain armed after a timeout. If bus
   access fails, `cut_power` can still deassert an independent HWEN.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire | T3 | Four properties and five Kani proofs for current steps, timeout codes, diagnostic masks and channel independence |
| Control | T2 | Ten scenarios for software and external operation, current limits, TX, temperature, interrupted enable, watchdog expiry, power and faults |
| Integration | T2 | Three tests for `Send`, fence and sync audits and removal over 998 CCI register accesses |

Using a CCI port over `ZeroMmio` and `NopHal` on x86-64 debug, start,
apply, wait and stop use 1104, 1232, 1312 and 1080 B. The WASI example
`lm3644_wasm_demo` runs a timed dual-channel pulse against the model.
The Criterion target covers brightness selection and plan generation.
No benchmark numbers are available.

## Known gaps

IR drive and standalone paired trigger operation are outside scope.
The model checks register behavior, TX, hardware timing and fault flags.
Analogue regulation, optical output, thermal behavior and physical
trigger timing require hardware validation. Continuous torch remains
enabled until explicitly disarmed or the hardware intervenes.
