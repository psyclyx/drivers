# pure-pl031

A pure, verified, `no_std` driver for the Arm PrimeCell PL031 real-time
clock and its two ST Microelectronics derivatives. It is the hardware
knowledge of Linux `drivers/rtc/rtc-pl031.c`, plus the calendar arithmetic
of `drivers/rtc/lib.c` it depends on, without the kernel: no `rtc_device`,
no `rtc_class_ops`, no wake-IRQ or PM plumbing. No allocation, no locks, no
atomics, no `unsafe`.

Builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`; runs against
the model under `wasmtime`
(`drivers/rtc/pl031/model/examples/pl031_wasm_demo.rs`) and on QEMU virt's
PL031 (`boot-qemu` scenario `pl031_rtc`).

## Scope

| Implemented | Where |
|-------------|-------|
| The register map with `RTC_*` names, `CR`, the interrupt bits, the ST registers (`YDR`, `YMR`, `YLR`, the clockwatch `TLR`/`TCR`) | `regs.rs` |
| `rtc_time64_to_tm`/`rtc_tm_to_time64` (proleptic Gregorian, years 0..9999 and beyond), `rtc_year_days`, `rtc_month_days`, `rtc_valid_tm`, the weekday; BCD; the ST v2 packed date word and BCD year (`pl031_stv2_tm_to_time`/`time_to_tm`) | `wire/` |
| `pl031_ids[]` as `AmbaMatch` rows, `arm_pl031`/`stv1_pl031`/`stv2_pl031` (`clockwatch`, `st_weekday`, `range_min`/`range_max`) | `quirks.rs` |
| `Rtc`: `pl031_probe` (`CR.EN` or `CR.CWEN`, the ST reset-weekday fix), read/set time for all three variants with range validation, read/set alarm, `pl031_alarm_irq_enable`, `pl031_interrupt` | `ctrl.rs` |

### Linux files covered

* `drivers/rtc/rtc-pl031.c`: `pl031_ids[]`, the three `pl031_vendor_data`, `pl031_probe`, `pl031_read_time`, `pl031_set_time`, `pl031_read_alarm`, `pl031_set_alarm`, the `stv2` variants of each, `pl031_alarm_irq_enable`, `pl031_interrupt`, `pl031_stv2_tm_to_time`, `pl031_stv2_time_to_tm`.
* `drivers/rtc/lib.c`: `rtc_time64_to_tm`, `rtc_tm_to_time64` (`mktime64`), `rtc_year_days`, `rtc_month_days`, `rtc_valid_tm`; `drivers/rtc/interface.c`'s `rtc_valid_range`.

## Layout and ownership

One `Rtc<M: Mmio>` per cell, owning the register handle and the variant.
Every method is synchronous and takes `&self`: the registers are the state
and the driver caches nothing. The PL031 has no busy bit, so nothing waits
and there is no `Timeouts` struct. Errors: `ControllerGone`,
`Invalid(Date | Weekday | OutOfRange { secs, min, max })`, `Unsupported(NotPl031 | NoAlarm)`.

The model (`drivers/rtc/pl031/model`) counts seconds from virtual time
(`sim::catch_up` at every access, so a read sees the second it is in), loads `LR`, fires
the alarm when the counter reaches `MR`, implements the ST variants with
the broken reset weekday, and injects a dead alarm and a vanished cell.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::time` | T3 | Kani `civil_days_roundtrip` (every day count from before year 0 to after 9999: a valid date that maps back), `days_civil_roundtrip` (every valid date in −1000..4000 maps to a day that maps back), `time_of_day_split` (every second of a day splits into an in-range hour, minute and second that recombine to it); with the unit test `split_secs_covers_the_st_range` (the floored day counts of the ST v2 range lie inside `civil_days_roundtrip`'s range) this composes to `to_secs(from_secs(s)) == s`. The day-range claim as a Kani harness verified once in 190 s and is kept out of the gate, `year_days_bounds`; proptests against an independent day-walking model |
| `wire::bcd`, `wire::stv2` | T3 | Kani `bcd_roundtrip`, `stv2_roundtrip` (every field of the packed word); Linux encodings |
| `Rtc` | T2 | scenario tests against the model: attach reads only; probe enables once; time round-trips and advances; alarm fires and is acknowledged; no alarm without the interrupt enabled; ST v2's date word and the reset weekday fix; faults (dead alarm times out, not a PL031, vanished cell); proptests `time_roundtrips_on_every_variant`, `alarm_fires_exactly_on_time` |
| Whole stack | T2+ | `pl031_wasm_demo` under `wasmtime`; `boot-qemu` `pl031_rtc` on QEMU 11.1.2: PrimeCell id `0x00141031`, probe, the host's date, an hour forward and back through `LR`, the alarm armed 2 s out and seen in `RIS` after 2.0 s, acknowledged |

`scripts/kani.sh -p pure-pl031`: 6 harnesses (38 s). 23 driver tests (12 unit, 9
scenario/fault, 2 property) and 3 in the model.

## Performance

`cargo bench -p pure-pl031` (criterion, `ArrayMmio`, x86_64, release; host
busy with other builds):

| Operation | Time |
|-----------|------|
| `read_time`, Arm (DR load + `rtc_time64_to_tm`) | 9.2 ns |
| `read_time`, ST v2 (DR + YDR loads, BCD decode) | 6.9 ns |
| `set_time`, Arm (validation + `mktime64` + LR store) | 8.4 ns |
| `handle_irq`, fired (MIS load, ICR store) | 1.6 ns |
| `DateTime::from_secs` | 11.5 ns |
| `DateTime::to_secs` | 4.3 ns |
| ST v2 date-word encode | 32.3 ns |

## Known gaps

* No wake-up IRQ / `device_init_wakeup` plumbing and no `rtc_update_irq`
  emulation; the caller's RTC layer owns those.
* The ST clockwatch timer registers (`TLR`, `TCR`) are named but not
  driven (Linux does not drive them either).
* The single-harness proof of `to_secs(from_secs(s)) == s` over the ST v2
  range does not finish in CBMC; it is established compositionally (Kani
  for the calendar and the time of day, a boundary test for the day split).
