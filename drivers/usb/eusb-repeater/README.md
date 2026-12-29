# halos-eusb-repeater (`eusb_repeater`)

## Scope and Linux sources

Single-port eUSB2 repeater controlled over I²C. The register addresses,
power handoff, readiness interval and retry policy follow
`drivers/phy/samsung/eusb_repeater.{c,h}`, including power notifications
from the external supply owner. This controller verifies mode and tuning
fields after writes. It can also report revision, mode, port and battery
charging status.

## Layout and ownership

* `regs` names the byte registers and global disable bit. `wire` validates
  each tune, including the range of the shifted field.
* `Controller` retains the slave address, borrowed settings, power epoch
  and suspend state. `i2c::Client` performs byte writes and combined
  write/read requests. All adapter and power resources stay with the host.
* `model` provides a target with reset defaults, delayed power readiness,
  write history and faults for missing acknowledgements and failed latches.

## Integration

1. Supply an ordered slice of `Tune` settings and a strict seven-bit
   address to `Config::new`. Tune masks and values are right justified.
   Repeated updates to the same register are applied in order.
2. Set up the pins and VDD33. Call `supply` on every power change,
   including during system sleep. The `data` argument indicates a pending
   data connection. When false, the port enters Disabled mode after the
   readiness interval. When true, call `start` before activating eUSB2.
   The `ready` method is also available to gate external RAP operations.
3. Serialize the repeater operations with any other accesses to these
   registers. Keep the supply stable for the duration of each request.
   The Linux interval is 3 ms from VDD33 valid. An adapter failure
   classified as transient is retried twice with 1 ms spacing.
4. Call `suspend` before taking the adapter offline. On `resume` the
   driver reconciles the latest power and data request. A retained
   running port needs no retune.
5. Stop eUSB2, call `stop` to disable the port, then optionally remove
   power. A failed tune attempts a disable while preserving the original
   error. Retry `stop` after any interrupted update or failed disable.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std, unsafe forbidden, scoped gate including clippy, wasm32, bare metal and docs |
| Register validation and masking | T3 | property test and 2 Kani harnesses |
| Power and transactions | T2 | 9 scenarios and a readiness property test covering suspend, retries, detector state and failed writes |
| Adapter boundary | T2 | surprise removal at every MMIO access through an Exynos HSI2C controller, fence and sync audits |
| Placement | T1 | Send test with an Exynos HSI2C adapter |

All 13 integration tests passed under Miri with four property cases. The `eusb_repeater_wasm_demo` example runs under
Wasmtime on `wasm32-wasip1`. Debug future sizes in bytes using `ZeroMmio`
and `NopHal` are 896 for supply, 952 for start, 864 for stop, 784 for
monitor and 984 for resume. The tuning benchmark compiles. No timing
measurements have been recorded.

## Known gaps

The driver covers the single-port UART and USB/eUSB tune banks.
Supply and pin sequencing, RAP transport, charger classification and
electrical calibration belong to the caller. The removal sweep uses an
already ready target because the USI model clocks the target a byte at a
time without forwarding timestamps. Timed scenarios use `SimI2c`, which
ticks the target at each transfer. No hardware or Linux trace comparison
has been run.
