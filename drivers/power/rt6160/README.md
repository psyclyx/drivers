# halos-rt6160

Richtek RT6160 buck-boost regulator driver for an I²C adapter. It uses
`halos-regulator` voltage arithmetic and `halos-gpio` for optional digital
enable and VSEL controls.

## Scope

Both VSEL banks support 2.025 through 5.2 V in 25 mV steps. The driver
configures active and suspend voltage, forced PWM or automatic switching,
and four slew rates. It preserves reserved fields, checks every changed
register, waits for voltage transitions and reports thermal, voltage,
current and power-good faults.

## Linux files covered

The reference is `drivers/regulator/rt6160-regulator.c`. Probe, volatile
status and DEVID, VSEL polarity, suspend voltage, mode, ramp table, error
flags and EN power-cycle semantics are covered. The implementation uses
a typed three-register configuration cache with explicit restore.
The Linux raw device ID check is optional here. PGSTAT set is reported
as `Faults::FAIL`, following `rt6160_get_error_flags`.

## Layout and ownership

`wire` describes addresses, masks, checked `Voltage` and the
`Settings` encoding. `ctrl::Controller` holds the last committed values.
The caller loans an I²C adapter and any GPIO controller for each request,
owns the load, selects safe voltage limits and serializes all register
access and VSEL transitions. This I²C target has no host MMIO, DMA or
interrupt handler.

## Integrating

1. Use `Config::new` with the target address and active VSEL polarity.
   Optionally set `initial` and `expected_id`. Without an initial image,
   probe reads the current settings and leaves the outputs unchanged.
2. Call `Controller::new`. With a GPIO for EN, call `enable`. Otherwise
   assert EN externally and call `start`. Either path waits for I²C.
3. Use `Voltage::exact` or `Voltage::within`, then `set_voltage` or
   `apply`. Call `select` to drive a physical VSEL GPIO and `status` to
   read current fault bits. Only a fully verified image is committed.
4. Call `disable` to deassert EN or `stop` before external power-down.
   Stage a new image with `configure` while off. Re-enable to restore it.
   Cancellation or an update fault requires `start` for recovery. A
   failed start can leave EN high. Use `disable` to release it.

## Interrupted transitions

Quiesce the bus and keep VSEL stable before restarting. The controller
retains the longest pending bank transition in `regulator::Settle`.
The two voltage registers are independent and the selected bank can
drive the output throughout an update. Bank changes via GPIO have
their own interval on the same monotonic clock. The controller waits
out any remaining time before rewriting selectors or reporting success.
An operation with an unknown completion time gets a full interval
starting when recovery begins.

`stop` leaves EN under external control, so pending timing survives
even across stop and start. `disable` can deassert EN immediately
during recovery. When the device is re-enabled the driver observes
the pending interval before driving EN, then waits for I²C readiness
and reapplies the last committed or staged settings.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Wire format | T3 | Three properties and three Kani harnesses for voltage mapping, field placement and status bits |
| Control | T2 | Twelve scenarios including both polarities, reset, discarded writes, lost completions, interrupted bank switches, shutdown and repeated recovery |
| Integration | T2 | Three tests for `Send`, fence and sync audits and removal at every one of 392 CCI register accesses |

On x86-64 debug with a CCI port over `ZeroMmio` and `NopHal`, start,
apply and status occupy 1112, 1080 and 904 B. The `rt6160_wasm_demo`
programs the regulator and restores it after reset. Criterion covers
voltage selection and field packing. No benchmark numbers are available.

## Known gaps

The output can change before an interrupted multi-register update is
recovered. No atomic hardware commit exists in this interface. The model
checks register masks, power loss, the startup interval and fault
reporting. It does not simulate analogue power conversion or qualify
any electrical load. No physical-silicon validation is claimed.
