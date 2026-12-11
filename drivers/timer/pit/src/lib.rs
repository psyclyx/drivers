//! # pure-pit
//!
//! A pure, verified, `no_std` driver for the Intel 8253/8254 Programmable
//! Interval Timer: the hardware knowledge of Linux
//! `drivers/clocksource/i8253.c` (the clockevent and clocksource over
//! channel 0), `arch/x86/kernel/i8253.c` (when the PIT is used at all) and
//! the channel-2 TSC calibration of `arch/x86/kernel/tsc.c`
//! (`pit_calibrate_tsc()`, `quick_pit_calibrate()`), without the kernel:
//! no clockevents framework, no `jiffies`, no `i8253_lock`. Every port,
//! control word, sequence and bound is Linux's and is cited where it is
//! used; where Linux is silent the Intel 8254 datasheet is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the four byte registers (`PIT_CH0`, `PIT_CH1`, `PIT_CH2`, `PIT_MODE`), `PIT_TICK_RATE`, the control word, the read-back command, the status byte and the port `0x61` gate/output bits as `bitfield!` types |
//! | [`wire`] | pure codecs: control word and read-back encode/decode, `PIT_LATCH` for a tick rate, ticks ↔ ns, the `i8253_read` free-running-counter rule, the `pit_calibrate_tsc` / `quick_pit_calibrate` arithmetic |
//! | [`ctrl`] | `Controller<M>` with `Config`/`Timeouts`: the clockevent operations, the latch read, the read-back, channel-2 one-shot, the counting check |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over the four registers
//! (on a PC `hw::PortWindow` at port `0x40`, byte offsets 0..3) and
//! [`Hal`](hw::Hal) for the clock and sleeping. No DMA, no
//! interrupts: channel 0's output is IRQ0 and the caller's 8259/IOAPIC
//! decide what to do with it.
//!
//! * one [`Controller<M>`](ctrl::Controller): the register handle and the configuration.
//!   Every method takes `&self`: the chip has no driver-side state worth
//!   caching (Linux keeps none either; `i8253_lock` is the caller's
//!   exclusion between the clockevent and clocksource paths).
//! * the speaker/gate port `0x61` is not a PIT register. Its bits are
//!   described as data ([`regs::NmiSc`], [`wire::gate`]) and the caller
//!   touches it; the TSC calibration loop that needs it
//!   ([`wire::calibrate`]) is split into the pure arithmetic here and the
//!   sampling loop in the caller.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. [`ctrl::Controller::read_count`] is a
//! latch command followed by two byte reads and must not interleave with
//! another access to the same chip: that is what `i8253_lock` protects in
//! Linux, and it is the caller's.
//!
//! ## Waiting
//!
//! Every programming operation is synchronous and never waits. The one
//! `async fn`, [`ctrl::Controller::verify_counting`], polls the latched count
//! through `Hal::sleep` for at most [`ctrl::Timeouts::counting`].
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (touches nothing) | `clockevent_i8253_init()` registration |
//! | handoff | none (firmware leaves channel 0 in mode 3; [`disable`](ctrl::Controller::disable) quiets it) | `pit_timer_init()` → `clockevent_i8253_disable()` when the PIT is not used |
//! | reset | [`disable`](ctrl::Controller::disable) | `clockevent_i8253_disable()` |
//! | configure | [`set_periodic`](ctrl::Controller::set_periodic), [`set_oneshot`](ctrl::Controller::set_oneshot) | `pit_set_periodic()`, `pit_set_oneshot()` |
//! | start | [`set_next_event`](ctrl::Controller::set_next_event) | `pit_next_event()` |
//! | stop | [`disable`](ctrl::Controller::disable) | `pit_shutdown()` |
//! | recover | [`verify_counting`](ctrl::Controller::verify_counting) (a PIT whose clock the chipset gated off: "Avoid the whack a mole game") | `use_pit()`'s refusal |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! pit = Controller::new(PortWindow::new(ports, 0x40), Config::pc())
//! pit.verify_counting(hal, Channel::Ch0).await?      // the chip counts at all
//! tick: pit.set_periodic(HZ)?                        // 0x34, LATCH lo, LATCH hi
//! or:   pit.set_oneshot(); pit.set_next_event(delta)?  // delta in 0xf..=0x7fff ticks
//! clocksource (UP only): state.read(pit.read_count(Channel::Ch0), jiffies, latch)
//! quiet: pit.disable()
//! TSC calibration: gate = NmiSc(inb(0x61)); outb(0x61, gate::set_high(gate)); pit.channel2_oneshot(calibrate::latch(ms));
//!                  loop { if NmiSc(inb(0x61)).is_set(NmiSc::TIMER2_OUT) { break } sample tsc }  -> calibrate::pit_calibrate_tsc(&samples, ms, loopmin)
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "pit";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use regs::{ControlWord, NmiSc, PIT_TICK_RATE, ReadBack, Status};
pub use wire::{Access, Channel, Control, Mode, StatusInfo};
