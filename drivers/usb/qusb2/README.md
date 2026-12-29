# halos-qusb2 (`qusb2`)

## Scope and Linux sources

Qualcomm QUSB2 v2 UTMI PHY with the v2 PLL, 0x240 tune bank, debug
multiplexer and D+/D− comparators. The sequences follow
`drivers/usb/phy/phy-msm-qusb-v2.c` and the register definitions in
`drivers/phy/qualcomm/phy-qcom-qusb2.c`.

The PHY votes rails and clocks, pulses reset, runs the common or dedicated
host tuning program, applies the HSTX fuse including zero, handles the
bandgap override, and checks core ready. Bus suspend sets the comparator
polarity opposite the current levels and strobes auto-resume before clock
gating. Resume verifies the PLL and pulses reset if necessary. A charger
can hold the DPDM supply and issue a D+ pulse while the UTMI consumer is
stopped. A debugger handoff keeps the analogue supplies alive.

## Layout and ownership

* `regs` describes one 1 KiB window of dword registers.
* `wire` validates tuning writes, extracts the fuse and maps line states.
* `Controller<'a, M>` borrows the programs and owns the MMIO handle,
  lifecycle and count of active power votes. The external resource callback
  owns the providers. No allocation, DMA or cache management is needed.
* `model` checks power order and timing against virtual time, models PLL
  acquisition and loss, and raises a level wake on D+/D− changes.

## Integrating

1. Pass an ordered slice of relative `Write` values to `Config::new`. Use
   `host_init` if the transceiver requires a separate host program.
   The platform owns all analogue tuning and calibration data.
2. Implement `async |resource, enable| -> bool`. Supply votes include
   voltage and load. Preserve shared enables belonging to other consumers.
   Treat absent optional gates as successful no-ops. Return false only if
   a change failed without taking effect. Keep the callback bounded.
3. Sample EUD before reset and build `Inputs`. Use `keep_eud` for a live
   debugger, then `start` when released. The charger can use `enable_dpdm`
   and `drive_dp_pulse` before `start`, or `stop` to release the supply.
4. Use `suspend` for bus suspend. Forward external wake to `resume`.
   Stop a quiescent consumer before a role switch or cable disconnect.
   After an error or cancelled operation finish `stop` before reuse.
   A failed release leaves its outstanding votes tracked for retry.
   `hw::lifecycle::Votes` tracks interruptions before and after each
   callback. On retry apply the requested state idempotently and
   re-establish gated clocks before resetting the port. A cancelled
   reset pulse still receives a full hold interval.
5. After permanent removal, isolate the port and synchronize interrupts.
   Use `release_removed` with removal-safe callbacks to withdraw claims
   without register accesses.

The driver checks the power-down level even after the dedicated host
program. It reports a failed PLL lock and dropped wake settings to the
owner. Linux logs the former and continues. A fresh fuse is applied
to the current tune byte on every start so role-specific pre-emphasis
survives.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Entire crate | T0 | no_std, unsafe forbidden, scoped gate including clippy, wasm32, bare metal and docs |
| Trim, writable window and line polarity | T3 | 3 property tests, 3 Kani harnesses |
| Cancellation | T2 | 64 provider boundaries through DPDM, charger pulse, role start, suspend, resume and shutdown. Reset timing, removal during retention and release without MMIO |
| Power, charging, suspend, resume | T2 | 8 scenario tests including all resource failures, late and stuck PLL, wake readback and removal |
| Full lifecycle | T2 | 2 audit tests covering fences and sync, and surprise removal at every access through charger, both roles and relock |
| Future placement | T1 | 1 Send test, whole test suite under Miri with four property cases |

16 integration tests total. The model example `qusb2_wasm_demo` runs
under Wasmtime on `wasm32-wasip1`. Future sizes in bytes with a ready
resource callback, `NopHal` and `ZeroMmio` in a debug build are 464
for start, 440 for suspend and resume, 296 for stop, 440 for enable_dpdm,
448 for drive_dp_pulse, 304 for keep_eud and 248 for release_removed.

`benches/datapath.rs` compiles PLL status, line mask and trim benchmarks.
No timings have been recorded.

## Known gaps

Only this QUSB2 v2 register layout is covered. The emulation-only reset
programs, EUD protocol, charger classification and external wake controller
belong outside this driver. Analytical timings and simulated lines do not
model the analogue eye. No physical PHY or Linux trace comparison was used.
