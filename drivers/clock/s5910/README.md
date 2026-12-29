# S5910 DCXO buffer

`halos-s5910` programs a single SPMI clock buffer. It follows
`drivers/misc/s5910/s5910.c` in the GS modules and the clock restart
sequence in `radio/samsung/s5400/modem_ctrl_s5100.c`.

## Integration

The host supplies a four-bit SID and both register programs. Each
`Step` holds a delay **before** the write, the 16-bit register and
the byte value. Supply only idempotent settings. Both programs are
checked against the documented writable ranges at construction.

- `read` and `low_power_mode` inspect the documented register map.
  The driver returns the raw DCXO mode. Its interpretation belongs
  to the owner of the register program.
- `turn_on` and `shutdown` execute the selected program in full.
  `restart` samples the initial mode after 10 µs, runs the turn-on
  program, waits 200 µs and samples again. Both delays are adjustable.
  The modem controller decides when to issue this restart.
- Every setting is written and read back, with up to three attempts
  on device faults or mismatches. Timeouts and removal propagate
  immediately. Recover the adapter first. `resume` repeats the first
  unverified step, including its delay. After external reset use
  `after_reset` to invalidate the previous state.
- As a `clock::Provider` the device has one gate with ID `()`. Only set
  `reference_hz` when the fixed reference frequency is known. Rate
  requests succeed for nonzero minima at or below this frequency.
  Use `clock::Manager` for multiple consumers and use its recovery
  path after a failed vote. Keep all sequencing under one owner.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | Bare metal, wasm32, no_std, clippy and docs |
| T1 | Sparse access ranges, two properties and configuration validation |
| T2 | Ordered writes and readback, retry limits, interrupted programs, fixed-rate votes and rollback |
| T2 | Exynos pin controller and GPIO SPMI stack, clock restart, probe audits and 967 MMIO removal boundaries |
| T3 | Kani checks register ranges and rate guarantees |

13 native tests and two Kani harnesses. The WASI demo exercises
restart and shutdown. Criterion compiles. No benchmark numbers recorded.

| 64-bit debug future over GPIO SPMI | Bytes |
| --- | ---: |
| low_power_mode / restart | 616 / 960 |
| turn_on / shutdown | 904 / 904 |
| resume / clock request | 840 / 920 |

## Limits

The host supplies clock tree and power policy. The model checks byte
transactions at each page and can reject or ignore writes. It does
not simulate oscillator stability or measure output frequency. No
physical hardware validation.
