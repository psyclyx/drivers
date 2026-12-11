# pure-pl031

A pure, verified, `no_std` driver for the Arm PrimeCell PL031 real-time
clock and its two ST Microelectronics derivatives. It is the hardware
knowledge of Linux `drivers/rtc/rtc-pl031.c` (the calendar arithmetic of
`drivers/rtc/lib.c` it depends on is `pure-rtc`'s) without the kernel: no `rtc_device`,
no `rtc_class_ops`, no wake-IRQ or PM plumbing. No allocation, no locks, no
atomics, no `unsafe`.

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; runs against
the model under `wasmtime`
(`drivers/rtc/pl031/model/examples/pl031_wasm_demo.rs`) and on QEMU virt's
PL031 (`boot-qemu` scenario `pl031_rtc`).

## Scope

| Implemented | Where |
|-------------|-------|
| The register map (`hw::regs!` map `PL031`) with `RTC_*` names, `CR`, the interrupt bits, the ST registers (`YDR`, `YMR`, `YLR`, the clockwatch `TLR`/`TCR`) | `regs.rs` |
| The ST v2 packed date word and BCD year (`pl031_stv2_tm_to_time`/`time_to_tm`), over `pure-rtc`'s `RtcTime` and BCD | `wire/` |
| `pl031_ids[]` as `AmbaMatch` rows, `arm_pl031`/`stv1_pl031`/`stv2_pl031` (`clockwatch`, `st_weekday`, `range_min`/`range_max`) | `quirks.rs` |
| `Controller`: `enable` (the rest of `pl031_probe`: `CR.EN` or `CR.CWEN`, the ST reset-weekday fix), read/set time for all three variants with range validation, read/set alarm, `pl031_alarm_irq_enable`, `take_irq` (`pl031_interrupt`), `irq_status`, `irq_handle` | `ctrl.rs` |

### Linux files covered

* `drivers/rtc/rtc-pl031.c`: `pl031_ids[]`, the three `pl031_vendor_data`, `pl031_probe`, `pl031_read_time`, `pl031_set_time`, `pl031_read_alarm`, `pl031_set_alarm`, the `stv2` variants of each, `pl031_alarm_irq_enable`, `pl031_interrupt`, `pl031_stv2_tm_to_time`, `pl031_stv2_time_to_tm`.
* `drivers/rtc/interface.c`'s `rtc_valid_range` (the calendar of `drivers/rtc/lib.c` is `pure-rtc`'s).

## Layout and ownership

One `Controller<M: Mmio>` per cell, owning the register handle and the variant.
Every method is synchronous and takes `&self`: the registers are the state
and the driver caches nothing. The PL031 has no busy bit, so nothing waits
and there is no `Timeouts` struct and no `Wait` vocabulary. Errors (`hw::errors!`): `Gone`,
`Invalid(Date | Weekday | OutOfRange { secs, min, max })`, `Unsupported(NotPl031 | NoAlarm)`.

The model (`drivers/rtc/pl031/model`) counts seconds from virtual time
(`sim::catch_up` at every access, so a read sees the second it is in), loads `LR`, fires
the alarm when the counter reaches `MR`, implements the ST variants with
the broken reset weekday, and injects a dead alarm and a vanished cell.
Its offsets come from the driver's `regs` map.

The interrupt path: `irq_handle()` (when `M: Clone`) gives the interrupt
context its own value; `take_irq()` reads `MIS`, acknowledges the alarm and
returns the causes (`Irq`, `.alarm()`), with no environment parameter, so
it cannot wait or log. The cell keeps its state in its registers, so there
is nothing to apply afterwards (no `on_irq`). The configuration comes from
the id: `Config::for_amba_regs(&regs)` reads `PeriphID` through
`hw::AmbaId::identify` and looks it up, returning `Error::Gone` when an id
register reads all ones (a departed cell) and `Unsupported::NotPl031` for
any other page; `Config::for_amba(id)` takes an id the firmware already
supplied. (Unlike the deleted `for_pci_config` one-liners, it carries the
gone/not-a-PrimeCell split, which `?` cannot: `Error` is `hw::Error<Vocab>`,
so the crate cannot implement `From<hw::NotAmba>` for it.)

## Verification

| Component | Tier | How |
|-----------|------|-----|
| Calendar and BCD | T3 | In `pure-rtc` (the harnesses that were here moved with the code) |
| `wire::stv2`, `rtc_valid_range` | T3 | Kani `stv2_roundtrip` (every field of the packed word), `stv2_year_bcd`, `stv2_reset_fix`, `range_check`; Linux encodings |
| `Controller` | T2 | scenario tests against the model: attach reads only; probe enables once; time round-trips and advances; alarm fires and is acknowledged; no alarm without the interrupt enabled; ST v2's date word and the reset weekday fix; faults (dead alarm times out, not a PL031 (`Unsupported::NotPl031`), vanished cell at the PeriphID read (`Config::for_amba_regs`: `Gone`), at attach and after it: `Gone` from `enable`, `is_enabled`, `read_time`, `read_alarm`, `alarm_irq_enable`, `IRQ_NONE` from `take_irq`; an all-ones counter on a live cell is still a time); proptests `time_roundtrips_on_every_variant`, `alarm_fires_exactly_on_time` |
| Surprise removal, ordering | T2 | `tests/audit.rs`, every variant: `probe::audit::{fences, sync}` clean over probe, time and alarm (no DMA); `probe::Faulty` with `GoneAfter { accesses: k }` for every `k` of PeriphID + attach + enable + time + alarm + IRQ: `Gone` or the intact result, never an all-ones time or alarm |
| Whole stack | T2+ | `pl031_wasm_demo` under `wasmtime`; `boot-qemu` `pl031_rtc` on QEMU 11.1.2: PrimeCell id `0x00141031`, probe, the host's date, an hour forward and back through `LR`, the alarm armed 2 s out and seen in `RIS` after 2.0 s, acknowledged (the QEMU checks bound host-clock steps generously, 30 s, and assert order: the read-back is never behind what was written, the alarm never fires before `MR`) |

`scripts/kani.sh -p pure-pl031`: 4 harnesses. 23 tests (the calendar and BCD tests moved to `pure-rtc`; 5 unit, 11
scenario/fault, 2 audit, 2 property, 3 in the model).

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p pure-pl031` (criterion, `ArrayMmio`, x86_64, release; host
busy with other builds):

| Operation | Time |
|-----------|------|
| `read_time`, Arm (DR load + `rtc_time64_to_tm`) | 9.2 ns |
| `read_time`, ST v2 (DR + YDR loads, BCD decode) | 6.9 ns |
| `set_time`, Arm (validation + `mktime64` + LR store) | 8.4 ns |
| `take_irq`, fired (MIS load, ICR store; measured as `handle_irq`) | 1.6 ns |
| `RtcTime::from_secs` (`pure-rtc`; measured here as `DateTime`) | 11.5 ns |
| `RtcTime::to_secs` | 4.3 ns |
| ST v2 date-word encode | 32.3 ns |

## Known gaps

* No wake-up IRQ / `device_init_wakeup` plumbing and no `rtc_update_irq`
  emulation; the caller's RTC layer owns those.
* The ST clockwatch timer registers (`TLR`, `TCR`) are named but not
  driven (Linux does not drive them either).
* The single-harness proof of `to_secs(from_secs(s)) == s` over the ST v2
  range is established compositionally in `pure-rtc`.
* `read_time`, `read_alarm`, `enable` and `is_enabled` return `Result`:
  `DR`/`MR` reading all ones (a valid 2106 time on ARM) costs one `CR`
  read to tell it from a departed cell. Linux returns the all-ones time.
