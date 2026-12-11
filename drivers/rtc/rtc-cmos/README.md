# pure-rtc-cmos

A pure, verified, `no_std` driver for the MC146818 real-time clock and its
CMOS RAM, the clock every PC has had since the AT. It is the hardware
knowledge of Linux `drivers/rtc/rtc-cmos.c` and
`drivers/rtc/rtc-mc146818-lib.c` (the update-cycle protocol, the register
order of every read and write, the BCD/binary and 12/24-hour forms, the
century and FADT alarm registers, the alarm window rules, the interrupt
flags, NVRAM) plus the calendar arithmetic of `drivers/rtc/lib.c`, without
the kernel: no `rtc_device`, no `rtc_lock`, no HPET alarm emulation, no
ACPI glue, no `nvmem`. No allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the MC146818 model under `wasmtime`
(`drivers/rtc/rtc-cmos/model/examples/rtc_cmos_wasm_demo.rs`).

## Scope

| Implemented | Where |
|-------------|-------|
| The 14 registers with Linux's `RTC_*` names and bits, `RegA`..`RegD` as `bitfield!` types, the index/data pair (`CMOS_READ`/`CMOS_WRITE`) with the NMI bit, bank 2 at `0x72`/`0x73` | `regs.rs` |
| BCD (`bcd2bin`, `bin2bcd`), `struct rtc_time`, `mktime64`, `rtc_time64_to_tm` (Neri–Schneider), `rtc_valid_tm`, `rtc_month_days`, `rtc_year_days`; the register encodings: `Encoding` from `RTC_CONTROL` and `RTC_ALWAYS_BCD`, 12-hour PM bit, year/century split and recombination, alarm fields with the `0xC0` "don't care" rule, the `RTC_RATE_SELECT` table | `wire/` |
| `mc146818_avoid_UIP` (seconds / `UIP` / seconds, callback, `UIP` / seconds, retried every `UIP_RECHECK_DELAY` on `Hal::now`), `mc146818_does_rtc_work`, `mc146818_get_time` + `rtc_valid_tm`, `mc146818_set_time` (`RTC_SET`, `RTC_DIV_RESET2` or the AMD bank-select rule, year first and seconds last), `cmos_read_alarm`, `cmos_validate_alarm`, `cmos_set_alarm`, `cmos_irq_enable`/`disable`/`checkintr`, `cmos_interrupt` (one-shot alarm), the periodic rate, `cmos_nvram_read`/`write` (skipping the FADT registers) | `ctrl.rs` |
| `Config::default_pc()` (century at `0x32`, `RTC_ALWAYS_BCD`, 128 bytes) and `Config::for_fadt(century, day_alrm, mon_alrm)`; `Timeouts::LINUX` (1000 ms for time, 10 ms for alarms, 100 µs poll) | `ctrl.rs` |
| `Error` with `Timeout { waiting_for: Wait::UipClear, .. }`, `ControllerGone`, `Invalid(..)`, `Unsupported(..)` | `error.rs` |

There is no PCI table: the RTC sits at a fixed port on every PC, so the
platform's knowledge arrives through the FADT (`Config::for_fadt`).

### Linux files covered

* `drivers/rtc/rtc-mc146818-lib.c`: `mc146818_avoid_UIP`,
  `mc146818_does_rtc_work`, `mc146818_get_time` (and its callback),
  `mc146818_set_time`, `apply_amd_register_a_behavior`.
* `drivers/rtc/rtc-cmos.c`: `cmos_do_probe` (the hardware half: address
  space, `RTC_VALID`), `cmos_read_alarm`, `cmos_validate_alarm`,
  `cmos_set_alarm`, `cmos_checkintr`, `cmos_irq_enable`, `cmos_irq_disable`,
  `cmos_alarm_irq_enable`, `cmos_interrupt`, `cmos_nvram_read`,
  `cmos_nvram_write`.
* `drivers/rtc/lib.c`: `rtc_month_days`, `rtc_year_days`,
  `rtc_time64_to_tm`, `rtc_valid_tm`, `rtc_tm_to_time64`; `kernel/time/time.c`
  `mktime64`; `include/linux/bcd.h`.
* `include/linux/mc146818rtc.h` (register and bit names), `arch/x86/include/asm/mc146818rtc.h`
  (`RTC_ALWAYS_BCD`, `RTC_PORT`), `arch/x86/kernel/rtc.c` (the x86 usage).

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency contract, waiting, Lifecycle table
src/regs.rs     register indices and bits, RegA..RegD bitfields, Regs<M> (the index/data pair)
src/wire/       bcd.rs fields.rs time.rs: pure codecs and calendar arithmetic, usable alone
src/ctrl.rs     Controller<M>, Config, Timeouts, IrqStatus, Alarm (async control path, sync irq/NVRAM)
src/error.rs    Error, Wait, Invalid, AlarmRange, Unsupported
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenario and property tests against pure-rtc-cmos-model through pure-sim
benches/        criterion: handle_irq and the codecs against ArrayMmio
```

One `Controller<M>` owns the register pair, the platform `Config` and the one
piece of state Linux keeps (`alarm_expires`). The chip has a single index
register, so whoever holds the `Controller` has the chip; the caller's
exclusion plays the part of `rtc_lock`. Register access takes `&self`;
`set_alarm` and `handle_irq` (which change `alarm_expires`) take `&mut self`.
The NMI policy (`Config::nmi_mask`), the HPET alarm emulation Linux layers
over the RTC, ACPI wake hooks and the system-time conversion belong to the
caller. There is no DMA and so no fences.

`Controller::new` reads `RTC_VALID` once (which writes the index port) and
writes no register.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::bcd` | T3 | Kani `bcd_roundtrip` (every byte); proptests |
| `wire::fields` (hours, year/century, alarm fields, rate table) | T3 | Kani `hours_roundtrip`, `year_roundtrip` (accepted exactly when Linux accepts), `alarm_field_roundtrip`, `rate_table`; proptests and Linux-value unit tests |
| `wire::time` (`mktime64`, `rtc_time64_to_tm`, `rtc_valid_tm`) | T3 | Kani `date_from_days_roundtrip` (every day 1970..2328: valid date, `mktime64` inverts it, `wday`/`yday` agree), `day_seconds_split` (every second of a day), `month_days_leap_rule`, `civil_and_validity`; the 64-bit seconds-to-days split that composes them is covered by proptests over 2^40 seconds (a single symbolic 64-bit harness did not finish in the gate's budget) |
| `regs` | T1 | Unit test of Linux's constants and bitfield positions |
| Read/set time, alarm, interrupts, NVRAM | T2 | 16 scenarios in `tests/bringup.rs`: attach reads only `RTC_VALID`, `mc146818_get_time` and `mc146818_set_time` register order, UIP window waited out, first update one second after a set, AMD register A rule, binary and 12-hour chips, with and without a century register, the NMI bit on every index write, `cmos_set_alarm` order and one-shot firing, the Day/Month/Year alarm ranges with FADT registers, periodic and update interrupts with `cmos_irq_enable`'s order, NVRAM with reserved registers and bank 2 |
| Fault handling | T2 | 9 scenarios in `tests/faults.rs`: UIP stuck (1000 ms bound for time, 10 ms for alarms, `does_rtc_work`), UIP for a few reads, an update racing the seconds revalidation, dead battery (`VRT`), garbage in the time registers (`Invalid::Time` + log), invalid times refused with no access, empty port at attach and vanishing later (`ControllerGone` at once) |
| Driver vs model | T1 | 3 proptests in `tests/prop.rs`: set/read round trip for any time in any chip encoding (BCD/binary × 12/24 h × century), the clock advances by virtual time, an alarm within the day fires at its second |
| Whole stack | T2+ | `rtc_cmos_wasm_demo` under `wasmtime` |

Counts: 17 unit/proptest tests in `src/`, 4 in the model, 28 scenario and
property tests in `tests/`; `scripts/kani.sh -p pure-rtc-cmos` runs 9
harnesses.

## Performance

`cargo bench -p pure-rtc-cmos` (criterion, `ArrayMmio`, x86_64, release
profile):

| Benchmark | What it measures | Time |
|-----------|------------------|------|
| `handle_irq` | `cmos_interrupt`: index/data for `RTC_INTR_FLAGS` and `RTC_CONTROL`, mask, decode | 5.6 ns |
| `bcd2bin` | one BCD byte | 0.84 ns |
| `decode_hours_12h_bcd` | the 12-hour PM form | 1.4 ns |
| `time64_to_tm` | `rtc_time64_to_tm` (Neri–Schneider) | 8.3 ns |
| `tm_to_time64` | `mktime64` | 3.0 ns |

(Measured while other benchmarks and Kani runs shared the machine; treat
the numbers as upper bounds.)

The time read itself is a control-path operation (it may wait out the update
cycle) and is not on any data path; `handle_irq` is the per-interrupt cost.

## Integrating

```text
cfg = Config::for_fadt(fadt.century, fadt.day_alrm, fadt.mon_alrm)  // or Config::default_pc()
rtc = Controller::new(PortWindow::new(ports, 0x70), cfg)?           // reads RTC_VALID only
rtc.does_rtc_work(hal).await?                                       // UIP clears within 1 s
now = rtc.read_time(hal).await?                                     // mc146818_get_time
rtc.set_time(&RtcTime::from_time64(unix))?                          // sync; RTC_SET holds updates
rtc.set_alarm(hal, &RtcTime::from_time64(unix + 60), true).await?   // cmos_set_alarm
IRQ 8: let st = rtc.handle_irq(); if st.alarm { .. }                // cmos_interrupt
```

The `Mmio` region is four bytes at port `0x70`: index at 0, data at 1, and
the bank-2 pair at 2/3 when `Config::address_space` is 256.

## Known gaps

* HPET RTC emulation (`hpet_mask_rtc_irq_bit`, `hpet_set_alarm_time`,
  `hpet_rtc_interrupt`): Linux routes the RTC interrupt through HPET timer 1
  on many PCs; that glue is the caller's (see `pure-hpet`).
* ACPI wake (`rtc_wake_setup`, `cmos_wake_setup`, `use_acpi_alarm`), suspend
  and resume (`cmos_suspend`/`cmos_resume`), `RTC_DST_EN` and the square-wave
  output enable are not driven.
* `Config::address_space` is trusted: a 256-byte configuration on a chip
  without the `0x72`/`0x73` pair reads all ones from bank 2 rather than
  `Unsupported::Bank2` (Linux sizes it from the port resource, which the
  caller does here).
* Alarms on a chip in 12-hour mode return `Unsupported::Alarm12Hour`, as
  `cmos_do_probe` refuses the alarm interrupt ("only 24-hr supported");
  reading and setting the time work in either mode.
* The Atari/DEC/MIPS variants (`RTC_PORT` elsewhere, `ARCH_RTC_LOCATION`,
  `RTC_DEC_YEAR`) are out of scope.
* `set_time` follows Linux in not waiting for the update cycle; the first
  update comes one second after the write (with `RTC_DIV_RESET2`).
