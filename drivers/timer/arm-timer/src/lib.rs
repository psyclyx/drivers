//! # halos-arm-timer
//!
//! A pure, verified, `no_std` driver for the Arm Generic Timer (the
//! "architected timer" every ARMv7/ARMv8 core carries): the hardware
//! knowledge of Linux `drivers/clocksource/arm_arch_timer.c`,
//! `arch/arm64/include/asm/arch_timer.h` and
//! `include/clocksource/arm_arch_timer.h` without the kernel: no
//! `clocksource`/`clock_event_device`, no cpuhp, no vDSO, no sched_clock.
//!
//! The timer is a set of system registers (`CNTFRQ_EL0`, `CNTPCT_EL0`,
//! `CNTVCT_EL0`, `CNTP_*_EL0`, `CNTV_*_EL0`, `CNTKCTL_EL1`) or, in its
//! memory-mapped form, a `CNTBaseN` frame. Reading and writing them is the
//! caller's (an `mrs`/`msr` pair at EL1, a trap in a hypervisor, a model in
//! a test), so the driver is generic over a [`SysReg`] the caller
//! implements; [`MemFrame`] is the implementation over an [`Mmio`] frame.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `CNTx_CTL` and `CNTKCTL` bit fields with Linux's names, the `CNTBaseN` frame offsets |
//! | [`control`] | request frame access and choose a timer and SPI via `CNTCTLBase` |
//! | [`sysreg`] | the [`SysReg`] trait, the [`Timer`] selector, [`MemFrame`] |
//! | [`clock`] | ticks ↔ nanoseconds, the counter width and maximum delta (`arch_counter_get_width`, `__arch_timer_check_delta`) |
//! | [`evtstream`] | the event stream divider and `CNTKCTL` encodings (`arch_timer_configure_evtstream`, `arch_counter_set_user_access`) |
//! | [`quirks`] | the erratum table shape (`ool_workarounds[]`) and the broken-`CVAL` MIDR list |
//! | [`ctrl`] | `Config`, PPI selection, [`ArchTimer`]: setup, one-shot programming, the interrupt handler |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! One [`ArchTimer<S>`] per CPU: it owns the register handle and the rate it
//! read. The caller owns the PPI (enabling it in its interrupt controller)
//! and the clock-event policy (what to do when the handler says the timer
//! fired). Nothing here allocates or waits; every method is synchronous and
//! `#[inline]`-small. There is no `Timeouts` struct because the driver
//! never polls a register: a timer either fires or it does not.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`ArchTimer::new`] (reads `CNTFRQ`; writes nothing) | `arch_timer_of_init` → `arch_timer_get_cntfrq`, `validate_timer_rate` |
//! | handoff | — (firmware configures `CNTFRQ`; the driver only reads it) | `arm,cpu-registers-not-fw-configured` |
//! | reset | [`shutdown`](ArchTimer::shutdown) | `arch_timer_shutdown` (`set_state_shutdown` in `__arch_timer_setup`) |
//! | configure | [`set_user_access`](ArchTimer::set_user_access), [`configure_evtstream`](ArchTimer::configure_evtstream) | `arch_counter_set_user_access`, `arch_timer_configure_evtstream` |
//! | start | [`set_next_event`](ArchTimer::set_next_event) | `set_next_event` / `erratum_set_next_event_generic` |
//! | stop | [`shutdown`](ArchTimer::shutdown) | `arch_timer_shutdown` |
//! | recover | [`take_irq`](ArchTimer::take_irq) masks a fired timer so a level PPI quiesces | `timer_handler` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg   = Config::for_cpu(Timer::Virt, midr)        // arch_timer_select_ppi picked the virtual timer at EL1
//! timer = ArchTimer::new(sysregs, cfg)?             // CNTFRQ, counter width, max delta
//! timer.shutdown(); timer.set_user_access(true)     // __arch_timer_setup, arch_counter_set_user_access
//! gic.enable_ppi(ppis.virt, Trigger::Level)         // check_ppi_trigger: level, as the DT says
//! timer.set_next_event_ns(1_000_000)?               // one-shot, 1 ms from now
//! irq handler: if timer.take_irq() { tick() }     // ISTATUS → IMASK; re-arm with set_next_event
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "arm-timer";

#[cfg(test)]
extern crate std;

pub mod clock;
pub mod control;
pub mod ctrl;
pub mod error;
pub mod evtstream;
pub mod quirks;
pub mod regs;
pub mod sysreg;

#[cfg(kani)]
mod proofs;

pub use ctrl::{ArchTimer, Config, Ppi, Ppis};
pub use error::{Error, Invalid, Result, Unsupported};
pub use hw::Mmio;
pub use quirks::Erratum;
pub use regs::{Cntkctl, Ctl};
pub use sysreg::{MemFrame, SysReg, Timer};
