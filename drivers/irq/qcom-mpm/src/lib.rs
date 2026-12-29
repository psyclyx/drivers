//! # halos-qcom-mpm
//!
//! Qualcomm Holi MPM wake IRQs and RPM suspend handshake.
//!
//! ## Layers
//!
//! [`Pin`] maps the interrupt domain and [`Settings`] groups wake masks.
//! [`Controller`] owns request RAM and the IPC doorbell. [`Wake`] lets
//! the caller restore pending edges in the appropriate interrupt domain.
//!
//! ## Who owns what
//!
//! Map the VMPM request RAM and IPC register separately. The caller
//! owns GIC/TLMM programming, IRQ affinity, RPM votes and the system
//! sleep transition. Use the MPM pin supplied by TLMM for GPIOs.
//!
//! ## Concurrency contract
//!
//! Serialize all changes to the shared bank words. Complete RPM sleep
//! votes and resolve outstanding acknowledgements before committing
//! the handoff. The IRQ handle reads latched status. It stays latched
//! until the next preparation. Synchronize the interrupt before rearming.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | msm_mpm_init |
//! | start | start | msm_mpm_irqchip_init |
//! | configure | configure, enable | msm_mpm_set_type, msm_mpm_enable_irq |
//! | suspend | prepare, enter_sleep | msm_mpm_timer_write, msm_mpm_enter_sleep |
//! | run | take_irq, on_irq | msm_mpm_irq |
//! | resume | resume | system_sleep_exit |
//! | stop | stop | restore request RAM |
//! | recover | stop | restore after interrupted update |
//!
//! ## Wiring it into a kernel
//!
//! Write the architectural compare value with `prepare`. Use `None` if
//! the counter has no deadline. `enter_sleep` is synchronous for late
//! suspend. Use `resume` for an aborted sleep or a wake without a delivered
//! IRQ. A dropped `prepare` can be retried or cancelled with `resume`.
//! The [rpm::sleep::Wake] interface exposes the same operations.
//! Iterate `Wake::replay` and re-pend each edge at the GPIO or GIC
//! parent. A configuration error in `Changing` requires `stop`.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, IrqHandle, State, Timeouts};
pub use error::{Error, Invalid, Result, Wait};
pub use hw::irq::Trigger;
pub use wire::{Mask, Pin, Settings, Wake};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-mpm";
