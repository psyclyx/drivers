//! # pure-rtc-cmos
//!
//! A pure, verified, `no_std` driver for the MC146818 real-time clock and
//! its CMOS RAM, the clock every PC has had since 1984: the hardware
//! knowledge of Linux `drivers/rtc/rtc-cmos.c`,
//! `drivers/rtc/rtc-mc146818-lib.c`, `drivers/rtc/lib.c`,
//! `include/linux/mc146818rtc.h` and `arch/x86/kernel/rtc.c`, without the
//! kernel: no `rtc_device`, no `rtc_lock`, no HPET emulation glue, no
//! ACPI, no `nvmem`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the 14 registers and their bits with Linux's `RTC_*` names; [`regs::Regs`], the index/data pair protocol (`CMOS_READ`/`CMOS_WRITE`) |
//! | [`wire`] | BCD, `struct rtc_time` and the calendar arithmetic (`mktime64`, `rtc_time64_to_tm`, `rtc_valid_tm`), the 12/24-hour and year/century encodings, alarm wildcards, the rate table; pure, usable alone |
//! | [`ctrl`] | `Config`/`Timeouts`, the async control path (`mc146818_avoid_UIP` around every time and alarm access), the sync interrupt handler, NVRAM |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements two traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over the four-byte port block at `0x70` (a `hw::PortWindow` over
//! the x86 port space, or a memory window where a chipset maps it) and
//! [`Hal`](hw::Hal) for the clock and sleeping. There is no DMA.
//!
//! * one [`Controller<M>`](ctrl::Controller): the register pair, the platform's
//!   [`Config`] (FADT register indices, address space, `RTC_ALWAYS_BCD`)
//!   and `alarm_expires`. The chip has one index register, so one task
//!   owns the `Controller` at a time, exactly as Linux's `rtc_lock` serialises
//!   every `CMOS_READ`;
//! * the caller owns the NMI policy (bit 7 of the index), the HPET alarm
//!   emulation Linux layers on top (`hpet_set_alarm_time` and friends),
//!   ACPI wake hooks, and the `rtc_time` ↔ `timespec` conversion beyond
//!   [`RtcTime::to_time64`](wire::RtcTime::to_time64).
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Register reads take `&self`
//! (the [`Mmio`](hw::Mmio) contract); the methods that change driver state take
//! `&mut self`. The caller keeps the index/data pair to one context at a
//! time.
//!
//! ## Waiting
//!
//! [`Controller::handle_irq`](ctrl::Controller::handle_irq), the enables and NVRAM
//! access never wait. [`read_time`](ctrl::Controller::read_time),
//! [`read_alarm`](ctrl::Controller::read_alarm), [`set_alarm`](ctrl::Controller::set_alarm)
//! and [`does_rtc_work`](ctrl::Controller::does_rtc_work) are `async fn` that
//! yield only through `Hal::sleep` inside `mc146818_avoid_UIP`'s loop,
//! bounded by a [`Timeouts`] value taken from Linux
//! (1000 ms for a time read, 10 ms for alarms, polled every 100 µs).
//! [`set_time`](ctrl::Controller::set_time) is sync: `mc146818_set_time` holds
//! updates off with `RTC_SET` instead of waiting.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `RTC_VALID`; writes nothing) | `cmos_do_probe` up to `cmos_rtc.iomem` |
//! | handoff | none (the chip has no firmware state to take over; [`is_valid`](ctrl::Controller::is_valid) reports the battery) | — |
//! | reset | none; [`set_time`](ctrl::Controller::set_time)'s `RTC_DIV_RESET2` restarts the divider chain | `mc146818_set_time` |
//! | configure | [`set_alarm`](ctrl::Controller::set_alarm), [`set_periodic_rate`](ctrl::Controller::set_periodic_rate) | `cmos_set_alarm`, `RTC_IRQP_SET` |
//! | start | [`alarm_irq_enable`](ctrl::Controller::alarm_irq_enable), [`periodic_irq_enable`](ctrl::Controller::periodic_irq_enable), [`update_irq_enable`](ctrl::Controller::update_irq_enable) | `cmos_irq_enable` |
//! | stop | the same with `false` | `cmos_irq_disable` |
//! | recover | none: a chip that never clears `UIP` is reported by [`does_rtc_work`](ctrl::Controller::does_rtc_work) and left alone | `mc146818_does_rtc_work` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg = Config::for_fadt(fadt.century, fadt.day_alrm, fadt.mon_alrm)   // or Config::default_pc()
//!   rtc = Controller::new(PortWindow::new(ports, 0x70), cfg)?
//!   rtc.does_rtc_work(hal).await?                                       // UIP must clear within 1 s
//!   now = rtc.read_time(hal).await?                                     // mc146818_get_time, rtc_valid_tm
//!
//! wake alarm:
//!   rtc.set_alarm(hal, &RtcTime::from_time64(now.to_time64() + 60), true).await?
//!   ...
//! IRQ 8 handler (or poll):
//!   st = rtc.handle_irq(); if st.alarm { .. }                           // cmos_interrupt
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "rtc-cmos";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Alarm, Config, Controller, IrqStatus, Timeouts};
pub use error::{AlarmRange, Error, Invalid, Result, Unsupported, Wait};
pub use wire::{AlarmTime, Encoding, RtcTime};
