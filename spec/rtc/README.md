# pure-rtc (`rtc`)

What every real-time-clock driver says about time, as pure functions: the
proleptic Gregorian calendar of Linux `drivers/rtc/lib.c` and the
binary-coded decimal of `include/linux/bcd.h`. `no_std`, no dependencies,
`#![forbid(unsafe_code)]`, no allocation. A `spec` crate (cohesion pass 4
D1): one external specification, shared by `pure-rtc-cmos` and
`pure-pl031`, and the BCD that `pure-ipmi`'s SEL timestamps need (Phase 4).

## Scope

| Item | Linux |
|------|-------|
| `RtcTime { year, month, day, hour, min, sec }`: the fields of `struct rtc_time`, numbered as people number them (the year is the year, January is 1) | `struct rtc_time` |
| `RtcTime::from_secs` / `to_secs` | `rtc_time64_to_tm` / `rtc_tm_to_time64` (`mktime64`) |
| `RtcTime::weekday`, `yday` | `tm_wday`, `rtc_year_days` |
| `RtcTime::is_valid` (calendar validity; any year) | the field checks of `rtc_valid_tm` |
| `is_leap_year`, `days_in_month`, `year_days` | `is_leap_year`, `rtc_month_days`, `rtc_year_days` |
| `days_from_civil`, `civil_from_days`, `split_secs` | the halves of `rtc_time64_to_tm` |
| `time::RTC_TIMESTAMP_*` | `include/linux/rtc.h` range ends |
| `bcd2bin`, `bin2bcd`, `bcd_is_valid` | `include/linux/bcd.h` |

Not `struct rtc_time`'s offsets: a register layer that stores Linux's
`tm_year`/`tm_mon` form (the MC146818's two-digit year) converts at the
register, where the offset is a hardware fact. Linux's `tm_year >= 70`
refusal is policy of its RTC core: `pure-rtc-cmos` applies it,
`pure-pl031`'s ST v2 range starts at year 0.

The day arithmetic is Hinnant's closed-form `days_from_civil` /
`civil_from_days` over `i64` days (Linux uses the equivalent
Neri–Schneider form over `u32`), so negative years and the whole
`RTC_TIMESTAMP_BEGIN_0000..=END_9999` range work without clamping.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `days_from_civil` / `civil_from_days` | T3 | Kani `civil_days_roundtrip` (every day from before year 0 to after 9999 is a valid date that maps back), `days_civil_roundtrip` (every valid date in −1000..10 000 maps to a day that maps back); proptests over ±1 000 000 days |
| `split_secs`, `RtcTime::{from,to}_secs` | T3 | Kani `time_of_day_split` (every second of a day); the day split at the range ends is a unit test (CBMC does not settle the symbolic 64-bit signed division), composing to `to_secs(from_secs(s)) == s`; proptest over the whole 0000..9999 range with the weekday advancing; proptest `to_secs` equals Linux's `mktime64` (an independent model) for 1970..10 000 |
| `days_in_month`, `year_days`, `is_valid` | T3 | Kani `month_days_leap_rule`, `year_days_bounds`, `validity_rule`; proptest `yday` against a day-count model |
| BCD | T3 | Kani `bcd_roundtrip` (every byte); proptests against a digit model |

Counts: 12 tests (11 unit tests and proptests, 1 doctest); 7 Kani harnesses
(`scripts/kani.sh -p pure-rtc`, all successful). The harnesses came from
`pure-pl031` and `pure-rtc-cmos` with the code (their duplicates merged).

## Performance

Every function is `const fn` and branch-light integer arithmetic. Measured
before the move (as `pure-pl031`'s `DateTime`, criterion, x86_64):
`from_secs` 11.5 ns, `to_secs` 4.3 ns.

## Known gaps

* No time zones, leap seconds or sub-second fields: an RTC has none.
* `ipmi`'s SEL timestamp BCD variant adopts this crate in cohesion pass 4
  Phase 4.
