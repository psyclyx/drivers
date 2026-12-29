# halos-pit

A pure, verified, `no_std` driver for the Intel 8253/8254 Programmable
Interval Timer: the hardware knowledge of Linux's i8253 clockevent and
clocksource, the "is the PIT usable" decision and the channel-2 TSC
calibration, as plain functions over four byte registers. No allocation,
no locks, no atomics, no `unsafe`, no dependencies beyond `halos-hw`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the 8254 model under `wasmtime`
(`drivers/timer/pit/model/examples/pit_wasm_demo.rs`, built for
`wasm32-wasip1`).

## Scope

| Implemented | Where |
|-------------|-------|
| Register map (`hw::regs!` map `PIT`: `PIT_CH0`, `PIT_CH1`, `PIT_CH2`, `PIT_MODE`, `PIT_READBACK`, so a `probe::Traced` port window prints `wr8 PIT_MODE <- {BCD=0 MODE=2 RW=3 SC=0}`), `PIT_TICK_RATE` and the 8254 datasheet's control word, read-back command and status byte as `bitfield!` types; port `0x61` (`NmiSc`) gate/speaker/OUT bits. `PIT_MODE` is typed `Reg<ControlWord>`, the same port as `PIT_READBACK: Reg<ReadBack>` | `regs.rs` |
| Control word / read-back / status codecs (`Control`, `ReadBackCmd`, `StatusInfo`, `latch_command`), the fixed Linux words (`0x34`, `0x38`, `0x30`, `0xb0`) | `wire/ctl.rs` |
| `PIT_LATCH` for a tick rate, ticks ↔ ns, the clockevent bounds `0xF..=0x7FFF`, `i8253_read()`'s jiffies-emulated free-running counter (`ClocksourceState`) | `wire/clock.rs` |
| `pit_calibrate_tsc()` / `quick_pit_calibrate()` arithmetic over caller-collected TSC samples (`CAL_LATCH`, `CAL2_LATCH`, the SMI sanity checks, the 500 ppm convergence and fail-fast tests, kHz) | `wire/calibrate.rs` |
| Port `0x61` manipulations of `tsc.c` / `pcspkr.c` (gate high + speaker off, OUT2) | `wire/gate.rs` |
| `Controller`: `set_periodic`, `set_oneshot`, `set_next_event`, `disable` (the KVM/QEMU-safe double mode write), `read_count` (latch + LSB/MSB), `read_back` (8254 status), `channel2_oneshot[_ms]`, `read_ch2_byte`, `verify_counting` (async, bounded) | `ctrl.rs` |

There is no quirk table and no `Config::for_pci`: the PIT sits at fixed
ports on every PC and Linux keys nothing on it. `Config::pc()` is the
constructor (8254, `Timeouts::LINUX`); set `is_8254 = false` for an 8253.

### Linux files covered

* `drivers/clocksource/i8253.c`: `i8253_read`, `pit_set_periodic`,
  `pit_set_oneshot`, `pit_next_event`, `clockevent_i8253_disable`,
  `pit_shutdown`, the clockevent bounds of `clockevent_i8253_init`.
* `arch/x86/kernel/i8253.c`: `use_pit`, `pit_timer_init` (the decision
  becomes `verify_counting` + `disable`).
* `arch/x86/kernel/tsc.c`: `pit_calibrate_tsc`, `quick_pit_calibrate`,
  `pit_expect_msb` bounds, `pit_verify_msb` (via `read_ch2_byte`), the
  `CAL_*`/`CAL2_*`/`MAX_QUICK_PIT_*` constants.
* `include/linux/i8253.h`, `include/linux/timex.h` (`PIT_TICK_RATE`).

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, concurrency contract, waiting, Lifecycle table
src/regs.rs       hw::regs! map PIT (the Reg consts plus a RegMap for tracers) and bitfield! types
src/wire/         ctl.rs clock.rs calibrate.rs gate.rs: pure codecs and arithmetic
src/ctrl.rs       Controller<M: Mmio>, Config, Timeouts::LINUX
src/error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported (Error = hw::Error<Vocab>)
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            bringup.rs faults.rs prop.rs against halos-pit-model via halos-sim
benches/          criterion data path against ArrayMmio
```

* One `Controller<M>` holds the register handle and the `Config`; every
  method takes `&self`. The chip holds all state; Linux caches none either.
* `i8253_lock` is the caller's: `read_count` is three accesses that must not
  interleave with another access to the chip.
* `ClocksourceState` (Linux's static `old_count`/`old_jifs`) is a separate
  value the caller owns beside its jiffies.
* Port `0x61` is not a PIT register: the caller owns it; the crate describes
  its bits (`NmiSc`, `wire::gate`). The TSC calibration loop spins on that
  port and `rdtsc`, so the loop is the caller's and the arithmetic is here.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `regs`, `wire::ctl` codecs | T3 | Kani: every control word decodes and re-encodes up to the mode aliases, read-back and status round-trip (`control_words_roundtrip`); channel indices, latch commands and Linux's fixed words (`channels_and_fixed_words`); unit and proptest round-trips |
| `wire::clock` | T3 | Kani: `latch_for_hz` rejects exactly the rates outside `MIN_HZ..=MAX_HZ`, which are exactly where Linux's quotient is 0 or above 16 bits (`latch_for_hz_domain`), and an exhaustive unit test checks every accepted rate against Linux's formula and nearest-count rounding (together: every `u32`); `i8253_read`'s rule from any prior state keeps the count at most the latch, below it within one jiffy and never above the previous count there (`clocksource_rule_stays_in_the_jiffy`); the value formula on top is in the jiffy, one below it for `count == latch`, and never underflows (`clocksource_value_formula`, 16-bit jiffies); proptests over read sequences |
| `wire::calibrate` | T3 | Kani: `latch_for_ms` is exactly `PIT_TICK_RATE * ms / 1000` when it fits (`latch_for_ms_exact`); `quick_pit_khz` is `None` exactly for `i == 0` and the 500 ppm tests do not overflow below 2^52 cycles (`calibration_arithmetic_total`); proptest: kHz is the TSC rate within 100 ppm |
| `wire::gate` | T1 | Unit tests against `tsc.c`'s bit values |
| `Controller` programming and reads | T2 | Scenario tests against the model: attach writes nothing, each Linux sequence's exact bytes and order (`0x34`/LSB/MSB, `0x38`, `0x30`×2 with zero count, `0xb0`), latch-then-two-reads, read-back status decode, 8253 refusal, channel 2 one-shot end on time |
| Faults | T2 | Clock gated off (`Timeout { Counting }` within `Timeouts::counting`, reported as an `Event::Waited` with no driver log line, recovery after the clock returns), vanished chip (`Gone`, programming stays harmless), a chip leaving after the first latch (`Gone` within two polls), an all-ones read-back byte (`Gone`), read-back sent to an 8253, channel 2 with gate low, byte-width-only accesses |
| Driver vs model | T1 | Proptests: any rate 19 Hz..=`PIT_TICK_RATE` is the reload the chip runs in mode 2; rates below 19 Hz rejected with no write; any delta loaded or rejected per the clockevent bounds; latched count equals the counting element and the elapsed time; channel 2 OUT rises at the programmed window; read-back reports the programmed mode |
| `probe` audits | T2 | `tests/audit.rs`: `audit::fences` and `audit::sync` clean over bring-up and every clockevent sequence (no DMA; the map is `regs::PIT`); `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of bring-up (counting check, read-back, periodic tick): `Gone` or, for the trailing writes only, the intact result |
| Whole stack | T2+ | `pit_wasm_demo` under `wasmtime` |

Counts: 12 unit tests in the crate, 8 bring-up, 10 fault, 6 property and
2 audit scenario tests, 5 model unit tests; 7 Kani harnesses, each under 3 s
(`scripts/kani.sh -p halos-pit`, all successful).

The model (`halos-pit-model`) computes every count and OUT level from
`cx.now()` at the access, so it needs no tick schedule; its time-dependent
accessors (`count`, `out`, `events`, `nmi_sc`, `set_gate2`) take the
instant explicitly.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-pit` (criterion, `ArrayMmio<1>`, x86_64, release
profile). The PIT data path never waits, so no `Hal` is involved.

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `read_count` | latch command + two byte reads (`i8253_read`'s port half) | 1.13 ns |
| `set_next_event` | bounds check + two byte writes (`pit_next_event`) | 1.13 ns |
| `set_periodic` | `PIT_LATCH` division + control word + two byte writes | 2.04 ns |
| `clocksource_read` | `i8253_read`'s free-running rule | 1.58 ns |
| `control_encode` | a control word encode | 1.53 ns |

`benches/datapath.rs::probe_read_count` is the `#[inline(never)]` entry a
reader can inspect with `cargo asm`. On real hardware each port access is an
`inb`/`outb` of roughly 1 µs; the driver's share is noise beside that.

## Integrating

```text
pit = Controller::new(PortWindow::new(ports, 0x40), Config::pc())   // touches nothing
pit.verify_counting(hal, Channel::Ch0).await?   // Timeout{Counting}: clock gated off; Gone: no chip
tick:     pit.set_periodic(HZ)?                 // 0x34, LATCH lo, LATCH hi
oneshot:  pit.set_oneshot(); pit.set_next_event(delta)?   // delta in 0xf..=0x7fff
clocksource (UP only): state.read(pit.read_count(Channel::Ch0), jiffies_before_latch, latch)
                       // .relatch == true: call pit.set_periodic(HZ) again (VIA686a)
quiet:    pit.disable()                         // when an HPET/LAPIC timer takes over
TSC calibration: outb(0x61, gate::gate_high_speaker_off(NmiSc(inb(0x61))).raw());
                 pit.channel2_oneshot(CAL_LATCH); s = PitSamples::start(rdtsc());
                 while !gate::out2(NmiSc(inb(0x61))) { s.sample(rdtsc()) }
                 khz = calibrate::pit_calibrate_tsc(&s, CAL_MS, CAL_PIT_LOOPS)
```

`Timeouts::LINUX.counting` is 1 ms (about 1193 input ticks): Linux has no
such check, so this is the bound a boot-time probe needs, not Linux's.

### Embedding

* Generic over exactly what it touches: `Controller<M: Mmio>`;
  `verify_counting` asks for `H: Sleep + Diag` and nothing else. Every other
  method is synchronous and takes no environment at all.
* `verify_counting`'s future is `Send` when `M: Sync` (it borrows the
  controller; `tests/bringup.rs::control_future_is_send`) and 256 bytes in
  a debug build. A caller without an executor polls it with
  `hw::exec::step`; with `Sleep::Delay = hw::time::Deadline` it yields
  instead of spinning.
* The wait is labelled (`Wait::Counting`): a caller observing
  `Diag::event` sees `pit: wait Counting ready|timed out after ..` with its
  bound and elapsed time. The driver logs nothing.
* No interrupt handle: channel 0's OUT *is* IRQ0 and the 8254 has no cause
  or acknowledge register, so there is nothing for a `take_irq` to read.
  The caller's PIC/IOAPIC acknowledges the line.
* No lifecycle `State`: the chip holds all state and every method takes
  `&self`, so there is nothing to `staged!`.

## Known gaps

* BCD counting (`Unsupported::Bcd`): Linux never uses it.
* Channel 1 is addressable but nothing programs it (DRAM refresh on an
  original PC).
* `verify_counting` reports `Gone` after two latched counts of `0xffff` in
  a row (a counting chip shows it for one 838 ns tick): a counter frozen at
  exactly `0xffff` is indistinguishable from an empty port.
* The calibration sampling loops (`pit_expect_msb`, the `pit_calibrate_tsc`
  spin) are the caller's; only their arithmetic and bounds are here.
* HPET/LAPIC "legacy replacement" interplay (`hpet_enable` disabling the PIT
  route) lives in `halos-hpet` and the caller.
* No T4 trace comparison against Linux yet; QEMU scenario is in
  `harness/boot-qemu-x86` (owned by that harness, not this crate).
