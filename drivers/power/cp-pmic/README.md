# CP PMIC warm reset

`halos-cp-pmic` provides the SPMI OTP version query and modem PMIC
warm-reset program from `radio/samsung/s5400/cp_pmic.c`. Its caller in
`modem_ctrl_s5100.c` owns modem reset and power transitions.

## Integration

Create a `Config` with a four-bit SID, the OTP version address and a
borrowed command list. The readable range is `0x030e..=0x067d` and
the reset write window is `0x0675..=0x067d`. Each `Step` has a delay
**after** the write, including the final one. The constructor checks
every register before issuing any transaction.

Call `otp_version` and `warm_reset` independently on the worker that
owns the bus and modem reset sequence. Both operations use up to two
attempts separated by 2 ms on device errors. Set the write retry count
to zero when the command or adapter cannot tolerate repeats. Timeouts
and removal propagate immediately.

| Reset phase | Recovery |
| --- | --- |
| `Ready` | No sequence outstanding |
| `Waiting` | `resume` observes the remaining retry delay and attempt budget |
| `Writing` or `Failed` | Recover the adapter and determine the write outcome before `resolve` |
| `Settling` | `resume` waits until the original deadline and advances to the next entry |

Use `Resolution::Applied` for a confirmed write. This starts a fresh
settling interval. `Resolution::Unwritten` selects a new attempt after
the retry delay. If the outcome is unknowable, reset the peripheral
through the platform and invalidate the old program with `after_reset`.
Keep power and clock resources until the sequence finishes.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | Bare metal, wasm32, no_std, clippy and docs |
| T1 | Access permissions, program timing and two properties |
| T2 | Four target pages, command history, fault injection, retries, cancellation in writes and delays |
| T2 | GPIO SPMI over Exynos pinctrl, probe audits and all 967 MMIO removal boundaries |
| T3 | Kani checks the access windows and configuration validation |

12 native tests and two Kani harnesses. The WASI demo reads the OTP
version and completes a synthetic reset routine. Criterion compiles.
No benchmark numbers recorded.

| 64-bit debug future over GPIO SPMI | Bytes |
| --- | ---: |
| otp_version | 640 |
| warm_reset / resume | 648 / 616 |

## Limits

The model tracks command acceptance and register values. External
reset effects and power sequencing belong to the modem owner. The host
supplies all board-specific values. No OTP programming interface or
physical hardware validation.
