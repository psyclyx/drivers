//! # halos-pl031
//!
//! A pure, verified, `no_std` driver for the ARM PrimeCell PL031 real-time
//! clock and its ST Microelectronics derivatives: the hardware knowledge of
//! Linux `drivers/rtc/rtc-pl031.c` without the kernel: no `rtc_device`, no
//! `rtc_class_ops`, no wake-IRQ or PM plumbing. The calendar arithmetic of
//! `drivers/rtc/lib.c` it relies on is `halos-rtc`'s ([`RtcTime`]).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the register map (`hw::regs!` map `PL031`) with Linux's `RTC_*` names, `CR`, the interrupt bits |
//! | [`wire`] | the ST v2 packed date word; pure, usable alone |
//! | [`quirks`] | `pl031_ids[]` as `AmbaMatch` rows and the three `pl031_vendor_data` variants |
//! | [`ctrl`] | `Config`, [`Controller`]: attach, enable, read/set time, alarm, interrupt |
//! | [`error`] | the error vocabulary (`hw::errors!`) |
//!
//! ## Who owns what
//!
//! One [`Controller<M>`] per cell: it owns the register handle and the
//! vendor variant. Every method is synchronous and takes `&self` (the
//! registers are the state; the driver caches nothing), so a kernel can
//! share it under whatever lock protects its RTC. Nothing waits: the PL031
//! has no busy bit, so there is no `Timeouts` struct and no `Wait`
//! vocabulary.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The interrupt context gets its
//! own value ([`Controller::irq_handle`], a clone over a second register
//! handle when `M: Clone`) whose [`take_irq`](Controller::take_irq) reads
//! and acknowledges `MIS` with no environment parameter, so it cannot log.
//! Its `ICR` write races nothing the control path does except
//! [`alarm_irq_enable`](Controller::alarm_irq_enable)'s own acknowledge,
//! which is idempotent.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (reads `CR`; writes nothing) | `pl031_probe` up to the first `writel` |
//! | handoff | — (the counter keeps running across resets; nothing to take over) | — |
//! | reset | — (the PL031 has no reset bit) | — |
//! | configure | [`Controller::enable`] (`CR.EN` or `CR.CWEN`, the ST weekday fix) | `pl031_probe` |
//! | start | [`Controller::set_alarm`], [`Controller::alarm_irq_enable`] | `pl031_set_alarm`, `pl031_alarm_irq_enable` |
//! | stop | [`Controller::alarm_irq_enable`]`(false)` | `pl031_alarm_irq_enable(0)` |
//! | recover | [`Controller::take_irq`] acknowledges `MIS.AI` | `pl031_interrupt` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg = Config::for_amba_checked(AmbaId::identify(&regs)?)?   // PeriphID -> pl031_ids row (Gone: id all ones; NotPl031)
//! rtc = Controller::new(regs, cfg)?; rtc.enable()?             // CR.EN (Gone: CR all ones)
//! now = rtc.read_time()?                    // RtcTime (Gone: DR and CR all ones), or read_counter()
//! rtc.set_alarm(&at, true)?                 // MR (+ YMR on ST v2), ICR, IMSC
//! irq: if irq.take_irq().alarm() { alarm fired }   // MIS.AI -> ICR.AI
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "pl031";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Alarm, Config, Controller};
pub use error::{Error, Invalid, Result, Unsupported};
pub use hw::AmbaId;
pub use quirks::{AmbaMatch, Variant, Vendor};
pub use rtc::RtcTime;
