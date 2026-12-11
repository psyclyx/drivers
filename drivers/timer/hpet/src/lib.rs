//! # pure-hpet
//!
//! A pure, verified, `no_std` driver for the IA-PC High Precision Event
//! Timer: the hardware knowledge of Linux `arch/x86/kernel/hpet.c` (the
//! block validation and sanitising of `hpet_enable()`, the clocksource
//! reads, the clockevent programming of `hpet_clkevt_*`, the FSB/MSI
//! route of `hpet_msi_write()`, the restore of `hpet_disable()`) without
//! the kernel: no clocksource/clockevents framework, no irq domain, no
//! CPU hotplug, no RTC emulation. Every register name, bit, sequence and
//! bound is Linux's and is cited where it is used.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the 1 KiB register block with Linux's `HPET_*` names as 32-bit `Reg`s and `bitfield!` types |
//! | [`wire`] | capability decoding, period → frequency, ticks ↔ ns, `clocks_calc_mult_shift`, `hpet_cnt_ahead`, the `-ETIME` rule, the FSB route word; pure, usable alone |
//! | [`ctrl`] | `Config`/`Timeouts`, the async control path: `enable` (validate, sanitise, counting check, legacy routing), `disable`, the main counter operations |
//! | [`timer`] | one comparator: route, trigger, one-shot, `set_next_event`, periodic with the write-twice rule, shutdown, mask/unmask |
//! | [`quirks`] | `hpet=` policy, the PC10 rule, the RTC-emulation rule, the well-known identities |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the 1 KiB block
//! (found through ACPI; `hpet_set_mapping()` is the caller's) and
//! [`Hal`](hw::Hal) for the clock, sleeping and logging. No DMA.
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle, the
//!   capabilities, the frequency, the boot configuration. Attach reads it,
//!   `enable` sanitises and checks it, `disable` restores it.
//! * one [`Timer<M>`](timer::Timer) per comparator in use, handed out by
//!   [`Controller::timer`](ctrl::Controller::timer) over a second register
//!   handle (or borrowed by [`timer_ref`](ctrl::Controller::timer_ref)).
//!   Each is `struct hpet_channel`: owned by the CPU whose clockevent it
//!   is; it touches its own 0x20-byte block, the main counter,
//!   `HPET_CFG.ENABLE` during periodic programming (as Linux does) and
//!   its `HPET_STATUS` bit.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Every programming operation
//! takes `&mut self`; the counter reads take `&self`. Linux's
//! `read_hpet()` lock dance for many CPUs reading one counter is the
//! caller's choice (a per-CPU clocksource or a seqlock around
//! [`read_counter`](ctrl::Controller::read_counter)).
//!
//! ## Waiting
//!
//! [`read_counter`](ctrl::Controller::read_counter),
//! [`set_next_event`](timer::Timer::set_next_event) and the state setters
//! never wait. [`enable`](ctrl::Controller::enable) and
//! [`set_state_periodic`](timer::Timer::set_state_periodic) are `async fn`
//! bounded by [`ctrl::Timeouts`] (`LINUX`: the `hpet_cfg_working()` and
//! `hpet_counting()` loops, the `udelay(1)` between comparator writes).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `HPET_ID`, `HPET_PERIOD`, `HPET_CFG`, every `HPET_Tn_CFG`; writes nothing) | `hpet_enable()` up to the first write |
//! | handoff | none (firmware leaves the block as it likes; the boot configuration is captured) | — |
//! | reset | [`restart_counter`](ctrl::Controller::restart_counter) | `hpet_restart_counter()` |
//! | configure | [`enable`](ctrl::Controller::enable), [`Timer::set_route`](timer::Timer::set_route), [`set_trigger`](timer::Timer::set_trigger) | `hpet_enable()`, `hpet_msi_write()`, `hpet_setup_irq()` |
//! | start | [`Timer::set_state_oneshot`](timer::Timer::set_state_oneshot) + [`set_next_event`](timer::Timer::set_next_event), [`set_state_periodic`](timer::Timer::set_state_periodic), [`unmask`](timer::Timer::unmask) | `hpet_clkevt_set_state_*`, `hpet_clkevt_set_next_event()`, `hpet_msi_unmask()` |
//! | stop | [`Timer::shutdown`](timer::Timer::shutdown), [`mask`](timer::Timer::mask), [`Controller::disable`](ctrl::Controller::disable) | `hpet_clkevt_set_state_shutdown()`, `hpet_msi_mask()`, `hpet_disable()` |
//! | recover | [`Error::Elapsed`] → re-arm (the clockevents `-ETIME` retry) | `clockevents_program_event()` retry |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! hpet = Controller::new(mmio_at(acpi_hpet_address), Config::default_x86())?
//! hpet.enable(hal).await?                       // hpet_cfg_working, sanitise, hpet_counting, legacy routing
//! clocksource: hpet.read_counter() at hpet.frequency_hz()  (MultShift::calc(freq, 1e9, maxsec) for cyc2ns)
//! t0 = hpet.timer(0, mmio)?                      // the tick timer (legacy: IRQ0)
//! t0.set_state_oneshot(); match t0.set_next_event(delta) { Err(Error::Elapsed) => re-arm further out, .. }
//! or: t0.set_state_periodic(hal, 1_000_000).await?   // 1 kHz, write-twice
//! per-CPU timers: t = hpet.timer(n, mmio)?; t.set_route(Route::Fsb(msi))?; t.unmask()?; t.set_state_oneshot(); ..
//! shutdown: t.shutdown(); hpet.disable()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "hpet";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod regs;
pub mod timer;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use timer::{Route, Timer, Trigger};
pub use wire::{Capabilities, FsbRoute, MultShift, TimerCaps};
