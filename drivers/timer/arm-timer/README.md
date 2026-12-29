# halos-arm-timer

A pure, verified, `no_std` driver for the Arm Generic Timer (the
"architected timer" in every ARMv7/ARMv8 core) and its memory-mapped
`CNTBaseN` frame. It is the hardware knowledge of Linux
`drivers/clocksource/arm_arch_timer.c` as plain arithmetic and register
sequences: no `clocksource`/`clock_event_device`, no cpuhp, no vDSO, no
`sched_clock`. No allocation, no locks, no atomics, no `unsafe`.

The timer is system registers (`CNTFRQ_EL0`, `CNTVCT_EL0`, `CNTV_*_EL0`,
`CNTKCTL_EL1`, ...), which a `forbid(unsafe)` crate cannot touch, so the
driver is generic over a `SysReg` trait the caller implements (`mrs`/`msr`
on bare metal; `harness/scenarios/src/arm_timer.rs` has one) and
ships `MemFrame`, the implementation over an MMIO frame, which the model
and tests use.

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; runs
against the model under `wasmtime`
(`drivers/timer/arm-timer/model/examples/arm_timer_wasm_demo.rs`) and on
QEMU's `cortex-a57` (`boot-qemu` scenarios `arm_timer_oneshot` and, with
the interrupt delivered through the GIC, `gic_timer_irq`).

## Scope

| Implemented | Where |
|-------------|-------|
| `CNTx_CTL` and `CNTKCTL` bit fields with Linux's names, the `CNTBaseN` frame offsets, `CNTHCTL` bits | `regs.rs` |
| `CNTCTLBase` frame grants and SPI selection, `CNTKCTL` save and restore | `control.rs`, `ctrl.rs` |
| `SysReg` (the system-register form), `MemFrame` (the `CNTBaseN` form, `CNTEL0ACR` for `CNTKCTL`), `Timer::{Phys, Virt}` | `sysreg.rs` |
| ticks ↔ nanoseconds without 128-bit arithmetic, `arch_counter_get_width` (40-year roll-over, clamped to 56..=64 bits), `__arch_timer_check_delta` (`max_delta`, 31 bits on broken-`CVAL` CPUs), `DIV_ROUND_CLOSEST` | `clock.rs` |
| `arch_timer_evtstream_enable`'s divider (closest power of two to 10 kHz), the `CNTKCTL` encoding with and without FEAT_ECV (`EVNTIS`), `arch_counter_set_user_access` | `evtstream.rs` |
| `ool_workarounds[]` as data (Freescale A008585, HiSilicon 161010101 by DT and ACPI OEM triple, Arm 858921, Arm 1418040), the X-Gene/Potenza broken-`CVAL` MIDR test | `quirks.rs` |
| `arch_timer_select_ppi`, the DT PPI order (`Ppis::ARM_RECOMMENDED` = QEMU virt's wiring), `ArchTimer::new` (`validate_timer_rate`, `clock-frequency` override), `arch_timer_shutdown`, `set_next_event` (CVAL then CTL), absolute deadlines, `timer_handler` (ISTATUS → IMASK), user access, event stream | `ctrl.rs` |

### Linux files covered

* `drivers/clocksource/arm_arch_timer.c`: `arch_timer_select_ppi`, `arch_timer_of_configure_rate`, `validate_timer_rate`, `arch_counter_get_width`, `__arch_timer_check_delta`, `arch_timer_shutdown`, `set_next_event`, `erratum_set_next_event_generic`, `timer_handler`, `arch_counter_set_user_access`, `arch_timer_evtstream_enable`, `arch_timer_configure_evtstream`, `ool_workarounds[]`, `arch_timer_ppi_names[]`.
* `include/clocksource/arm_arch_timer.h` (`ARCH_TIMER_CTRL_*`, `ARCH_TIMER_USR_*`, `ARCH_TIMER_EVT_*`), `arch/arm64/include/asm/arch_timer.h` (the `isb` placement the `SysReg` contract asks for).

* [LineageOS arm_arch_timer.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/clocksource/arm_arch_timer.c) and
  [arm_arch_timer.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/clocksource/arm_arch_timer.h) for `arch_timer_mem_find_best_frame`,
  `arch_timer_mem_frame_register` and `arch_timer_cpu_pm_notify`.

## Layout and ownership

For memory timers, pass the control frame and up to eight enabled
interrupt pairs to `control::select`. It reads back the grants, prefers
the first virtual timer and falls back to the last accessible physical
timer. It leaves permissions on probed frames as Linux does. Map the
selected frame, call `Selection::attach` and use its SPI. For per-CPU
power transitions, keep the result of `save_access` with its CPU.
Call `restore_access` on resume or aborted entry and use the return value
to restore event-stream availability.

One `ArchTimer<S: SysReg>` per CPU: it owns the register handle and the rate
it read. The caller owns the PPI (enabling it in its interrupt controller;
see `halos-gic`) and the clock-event policy. Every method is synchronous and
`#[inline]`-small; there is no `Timeouts` struct because the driver never
polls a register (a timer fires or it does not). Errors are `hw::Error`
over an `errors!` vocabulary with no `Wait` block: `Gone` (a frame
reading all ones), `Invalid(DeltaTooLarge)` and `Unsupported(NoRate |
NoInterrupt)`.

The IRQ context needs nothing but the timer: `take_irq(&self)` reads
`ISTATUS`, masks a fired timer and returns whether it was this timer's, with
no `hal`, no state and no logging, so `ArchTimer` is its own IRQ handle (one
per CPU, like the registers). `regs::frame::CNTBASE` is the `hw::regs!` map
of the `CNTBaseN` frame; the model takes its offsets from it.

The model (`drivers/timer/arm-timer/model`) is a `CNTBaseN` frame: physical
and virtual counters from virtual time (`sim::catch_up` at every access, so a read sees
the counter *now*), both timers with `ISTATUS`/`IMASK` and level outputs,
`TVAL` writes, `CNTEL0ACR`, and faults (a stuck counter, `CNTFRQ` zero, a
vanished frame).

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `clock` widths and deltas | T3 | Kani `width_and_delta` (every rate: width in 56..=64, the 40-year roll-over covered, `max_delta` consistent, 31 bits on broken-`CVAL` CPUs), `round_closest` |
| `clock` conversions | T1 | proptests `ticks_to_ns_matches_u128`, `ns_to_ticks_matches_u128`, `round_trip_never_undershoots` against `u128` reference arithmetic at arbitrary rates; known values. Not Kani: the claim is an equivalence of 64-bit division circuits, which CBMC did not settle in over three minutes even for one concrete rate (40+ minutes symbolic) |
| `evtstream` | T3 | Kani `evtstream_divider_and_encoding` (every rate: the divider is Linux's rounding, the encoding fits the 4-bit field or uses `EVNTIS`); Linux examples |
| `quirks` | T3 | Kani `broken_cval_is_xgene_potenza` (every MIDR); table lookups |
| `control` | T3, T2 | Kani checks the grant bits. Randomized eight-frame tests cover selection. Model tests include one-shot delivery, suspend and abort, and removal at all 17 control accesses. |
| `ArchTimer` | T2 | scenario tests against the model: attach reads only; one-shot fires on time and the handler masks; deadlines and the `max_delta` limit; the physical timer and broken-`CVAL` widths; rate override and erratum flags; user access and the event stream through `CNTEL0ACR`; `hw::wait::until` composed with the timer; faults (stuck counter never fires, zero frequency needs an override, vanished frame: `set_next_event`/`set_deadline` are `Gone` and `take_irq` does not claim it); proptest `oneshot_fires_exactly_at_delta` |
| `probe` audits | T2 | `tests/audit.rs`: `audit::fences` and `audit::sync` clean over setup, the event stream, one-shot, deadline and shutdown (map `regs::frame::CNTBASE`); `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of attach, setup and the first one-shot: `Gone`, or the intact result when only the one-shot's two writes were lost |
| Whole stack | T2+ | `arm_timer_wasm_demo` under `wasmtime`; `boot-qemu` `arm_timer_oneshot` on QEMU 11.1.2 (`CNTFRQ` 62.5 MHz, 57-bit counter, a 1 ms one-shot firing after ~1.27 ms of busy polling, masked by the handler, the event stream on and off); `gic_timer_irq` takes the timer's PPI 27 through the GIC |

`scripts/kani.sh -p halos-arm-timer`: 4 harnesses. 29 driver tests (15 unit,
10 scenario/fault, 1 property, 3 audit) and 2 in the model.

The model's counter is sampled at every register access (`sim::catch_up` at every access,
added to `halos-sim` for this crate). Before that it only advanced when the
simulator ticked it, so a read between ticks returned a stale counter and
`set_next_event` computed `CVAL` from it; the property test caught it.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-arm-timer` (criterion, registers in `ArrayMmio` through
`MemFrame`, x86_64, release; host busy with other builds):

| Operation | Time |
|-----------|------|
| `set_next_event` (CTL read, counter read, CVAL write, CTL write) | 1.45 ns |
| `take_irq`, fired (CTL read, CTL write) | 1.34 ns |
| `take_irq`, not ours (CTL read) | 1.18 ns |
| `now_ns` (counter read + conversion) | 2.91 ns |
| `ticks_to_ns` | 3.25 ns |
| `ns_to_ticks` | 2.50 ns |

## Known gaps

* The erratum workarounds are data: a caller whose CPU matches an
  unstable-counter erratum implements the re-read loop in its `SysReg`
  (Linux's `read_cntvct_el0` variants); the driver only records the match.
* The caller parses DT/GTDT and maps timer frames. No standalone
  `CNTReadBase` or EL2 (`CNTHP_*`/`CNTHV_*`) register access.
  A hypervisor's `SysReg` maps the timers selected by `Ppi::HypPhys`
  and `Ppi::HypVirt`.
* The caller owns `CNTVOFF` programming and `sched_clock`/vDSO plumbing.
