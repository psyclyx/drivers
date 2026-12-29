# halos-hpet

A pure, verified, `no_std` driver for the IA-PC High Precision Event Timer.
It is the hardware knowledge of Linux `arch/x86/kernel/hpet.c` (block
validation and sanitising, the counter reads behind the clocksource, the
clockevent programming, the FSB/MSI route, the restore on disable, every
bound) without the kernel: no clocksource/clockevents framework, no irq
domain, no CPU hotplug, no RTC emulation. No allocation, no locks, no atomics,
no `unsafe`, no DMA.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; the
same code drives the model under `wasmtime`
(`drivers/timer/hpet/model/examples/hpet_wasm_demo.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| The 1 KiB block with Linux's `HPET_*` names: `HPET_ID`, `HPET_PERIOD`, `HPET_CFG`, `HPET_STATUS`, `HPET_COUNTER`/`_HI`, per timer `HPET_Tn_CFG`, `Tn_INT_ROUTE_CAP`, `HPET_Tn_CMP`, `HPET_Tn_ROUTE` as one `hw::regs!` map `HPET` (the timer blocks are `array(32, 0x20)` rows) and `bitfield!` types | `regs.rs` |
| Capability decode (`HPET_ID`), period → frequency, ticks ↔ ns, `clocks_calc_mult_shift()`, `hpet_cnt_ahead()`, the `-ETIME` rule of `hpet_clkevt_set_next_event()`, the periodic delta bounds, the FSB route word | `wire/` |
| `hpet_enable()`: attach reads only; `hpet_cfg_working()` (the SB700 all-ones warm-up, bounded), period range check, the "Unknown bits" sanitising of `HPET_CFG` and each `Tn_CFG`, `hpet_counting()`, legacy routing; `hpet_disable()` restoring the boot configuration; `hpet_{stop,start,reset,restart}_counter()`; the hi-lo-hi 64-bit read (at most four loads, no retry loop); `State` (`staged!`) through `hw::lifecycle::enter` | `ctrl.rs` |
| One comparator as `struct hpet_channel`: I/O APIC route checked against `Tn_INT_ROUTE_CAP`, FSB route (`hpet_msi_write()` data then address, then `FSB_EN`), edge/level trigger, `hpet_clkevt_set_state_{oneshot,periodic,shutdown}()` with the periodic write-twice/`SETVAL` protocol and `udelay(1)`, `hpet_clkevt_set_next_event()`, `hpet_msi_{mask,unmask}()`, `take_irq` (read and acknowledge its `HPET_STATUS` bit) | `timer.rs` |
| `hpet=` policy, `hpet_is_pc10_damaged()`, the RTC-emulation/legacy rule, well-known identities | `quirks.rs` |

There is no PCI table: the block is found through ACPI (`hpet_address`) or
forced by the chipset quirks in `arch/x86/kernel/quirks.c`; both are the
caller's, and `Config::LINUX` holds Linux's x86 defaults.

### Linux files covered

* `arch/x86/kernel/hpet.c`: `hpet_enable`, `hpet_cfg_working`, `hpet_counting`,
  `hpet_disable`, `hpet_{stop,start,reset,restart}_counter`, `hpet_enable_legacy_int`,
  `hpet_clkevt_set_state_{periodic,oneshot,shutdown}`, `hpet_clkevt_set_next_event`,
  `hpet_cnt_ahead`, `hpet_msi_write`, `hpet_msi_{mask,unmask}`, `hpet_is_pc10_damaged`,
  `hpet_setup`, `read_hpet` (the read, not the lock dance).
* `include/linux/hpet.h`, `arch/x86/include/asm/hpet.h` (register and bit names),
  `kernel/time/clocksource.c` (`clocks_calc_mult_shift`).

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency contract, waiting, Lifecycle, kernel wiring
src/regs.rs     register map
src/wire/       mod.rs (capabilities), clock.rs (frequency, mult/shift, cnt_ahead), fsb.rs (route word)
src/ctrl.rs     Config, Timeouts::LINUX, Controller (attach, enable, disable, counter)
src/timer.rs    Timer: one comparator (sync data path, async periodic programming)
src/quirks.rs   Policy, pc10_damaged, identities
src/error.rs    hw::errors! vocabulary (Wait, Invalid, Unsupported) and `Elapsed`, the data path's -ETIME answer
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario tests against halos-hpet-model through halos-sim
benches/        criterion data path against ArrayMmio
```

* `Controller<M>` owns the register handle, the decoded capabilities, the
  frequency and the boot configuration it restores on `disable`.
* `Timer<M>` is one comparator, owned by whoever owns that clockevent
  (typically one CPU). `Controller::timer(n, mmio)` hands one out over a
  second register handle; `timer_ref(n)` borrows the controller's.
* Counter reads take `&self`; every programming operation `&mut self`. Many
  CPUs reading one counter (Linux's `read_hpet()` lock) is the caller's choice.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::clock` frequency, mult/shift, `cnt_ahead`, `next_event_ok` | T3 | Kani: `frequency_range` (acceptance over all of `u32`; value and bounds at Linux's two limits, QEMU's and the ICH's period), `counter_comparisons` (`cnt_ahead` is antisymmetric except exactly half the 32-bit range apart, where both directions read as ahead), `mult_shift_fits` (QEMU and ICH frequencies, `maxsec` 1..=4096: no 64-bit overflow, one second within 0.1 %); proptests against Linux's `clocks_calc_mult_shift` |
| `wire::clock` ticks ↔ ns, `periodic_delta` | T1 | Proptests against a `u128` model over every legal period (`ticks_ns_roundtrip_within_one_tick`, `periodic_delta_accepts_exactly_the_clockevent_bounds`). No Kani harness: the 128-bit multiply-divide does not finish in CBMC even at 24-bit inputs |
| `wire` capability decode, FSB route word | T3 | Kani: `capabilities_decode`, `fsb_route_roundtrip`; proptest round trips |
| `regs`, `quirks` | T1 | Unit tests: offsets and masks against `hpet.h`, the PC10 rule |
| `Controller` (attach, enable, disable, counter) | T2 | 8 bring-up scenarios: attach reads only, `hpet_enable()` write order, legacy routing policy, counter rate, stop/restart, hi-lo-hi across a 32-bit wrap, RW1C status, boot configuration restored |
| `Timer` | T2 | 9 timer scenarios: one-shot level/edge, `-ETIME`, periodic write-twice with `SETVAL` firing at the period, periodic → one-shot, 32-bit comparator wrap, I/O APIC route mask, FSB route order and MSI vector, `timer_ref` |
| Fault handling | T2 | 9 fault scenarios: `HPET_CFG` never valid (`Gone`, reported as `Event::Waited` with no log line), SB700 warm-up within the bound, counter not counting (`Timeout { Counting }`, the block `Failed`), block vanishing after attach, between `HPET_ID` and `HPET_PERIOD`, during the timer walk, and after the first counter read of `hpet_counting()` (all `Gone`, the last within two polls), shortened `Timeouts`, `Display` |
| `probe` audits | T2 | `tests/audit.rs`: `audit::fences` and `audit::sync` clean over attach, enable, one-shot, periodic, shutdown and disable (no DMA; the map is `regs::HPET`); `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of attach and enable: `Gone`, or the intact result when only the trailing legacy-routing write was lost |
| Driver vs model | T1 | 3 proptests: counter tracks virtual time at any legal period; a one-shot fires exactly at the comparator, never before; `set_next_event`'s verdict equals Linux's arithmetic |
| Whole stack | T2+ | `hpet_wasm_demo` under `wasmtime` |

Counts: 44 tests (12 unit/proptest in `src/`, 32 scenario/property/audit
in `tests/`); `scripts/kani.sh -p halos-hpet` runs 5 harnesses (about 10 s).

The model (`halos-hpet-model`) follows QEMU `hw/timer/hpet.c` (identity
`0x8086a201`, 3 timers, 100 MHz, 64-bit, legacy routing). It brings its
counter and comparators to `cx.now()` at every register access, so a read
sees the exact counter at any virtual time, and asks to be ticked only at
its next comparator match (the only thing that raises an interrupt between
accesses).

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-hpet` (criterion, `ArrayMmio`, x86_64, release profile):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `read_counter` | one `HPET_COUNTER` load | 0.45 ns |
| `read_counter64` | hi, lo, hi loads and the compare | 0.46 ns |
| `set_next_event` | counter load, comparator store, counter load, `-ETIME` verdict | 1.96 ns |
| `cnt_ahead` | `hpet_cnt_ahead()` | 1.15 ns |

`benches/datapath.rs::probe_set_next_event` is the `#[inline(never)]` entry
for `cargo asm`.

## Integrating

```text
hpet = Controller::new(mmio_at(acpi_hpet_address), Config::LINUX)?   // reads only
hpet.enable(hal).await?                         // cfg_working, sanitise, counting, legacy routing
clocksource: hpet.read_counter() / read_counter64() at hpet.frequency_hz()
t0 = hpet.timer(0, mmio)?; t0.set_state_oneshot();
match t0.set_next_event(delta) { Err(Elapsed) => re-arm further out, .. }
or: t0.set_state_periodic(hal, period_ns).await?
irq: if t.take_irq() { .. }   // level-triggered: read and ack this timer's HPET_STATUS bit
stop: t.shutdown(); hpet.disable(hal)
```

### Embedding

* `Controller<M: Mmio>` and `Timer<M>` are generic over the register handle
  only. `enable` asks for `H: Sleep + Diag`, `Timer::set_state_periodic`
  for `H: Sleep` (its one `udelay(1)`), `disable` for `Diag` (it reports
  the transition); everything else takes no environment.
* Futures (debug build): `enable` 384 bytes, `set_state_periodic` 40
  bytes; both `Send` when `M: Sync` (`tests/bringup.rs::control_futures_are_send`).
* Interrupts: each `Timer` is its own interrupt handle, a separate value
  that can live with the CPU it interrupts. `take_irq()` reads its
  `HPET_STATUS` bit and acknowledges it; `irq_status()` peeks. A caller
  with one line for the block uses `Controller::take_irq()` (read all,
  ack what was read). Edge-triggered and FSB timers have nothing to
  acknowledge.
* `set_next_event` returns `Result<(), Elapsed>`: `-ETIME` is the data
  path's answer, not a failure, so it is a one-word type rather than the
  crate's `Error`.
* Observability: the two waits are labelled (`Wait::CfgWorking`,
  `Wait::Counting`) and the block's `State` is `staged!`, so a caller
  observing `Diag::event` sees `hpet: wait Counting timed out after ..`
  and `hpet: Attached -> Enabled (Running)` with no driver log line.

## Known gaps

* No RTC emulation (`hpet_rtc_*`, `CONFIG_HPET_EMULATE_RTC`) and no
  `/dev/hpet` character device (`drivers/char/hpet.c`).
* The chipset force-enable quirks (`arch/x86/kernel/quirks.c`
  `force_hpet_address`, ICH/VT8237/NVIDIA/ATI) are the caller's; they poke
  chipset configuration space, not the HPET.
* Per-CPU channel allocation (`hpet_select_clockevents()`, hotplug) and the
  irq-domain plumbing are policy, left to the caller.
* `Controller::new` reads `HPET_ID` before any wait, so an SB700 whose SMM
  emulation still answers all ones at attach is `Gone`; Linux runs
  `hpet_cfg_working()` first. `enable` waits for `HPET_CFG` as Linux does.
* The QEMU scenario (`harness/scenarios/src/hpet.rs`, x86) times the
  clocksource against the TSC with bracketed reads and the periodic mode
  in the HPET's own ticks, so a busy host cannot fail it.
