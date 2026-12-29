//! # halos-exynos-pinctrl
//!
//! Google Tensor G4 (Zuma Pro) pin control and external interrupts.
//!
//! ## Layers
//!
//! [`pins`] describes the bank layout. [`regs`] and [`wire`] hold
//! register offsets and encodings. [`ctrl`] programs one group and
//! multiplexes external interrupts. [`suspend`] retains a complete group.
//!
//! ## Who owns what
//!
//! The platform identifies the 4 KiB resource with [`Group::at`], owns
//! its clocks and security assignment, and programs the parent wake
//! controller. The driver changes only the requested fields.
//!
//! ## Concurrency contract
//!
//! Use one [`Controller`] per group for shared-word changes. A cloned
//! [`IrqHandle`] may service active lines concurrently. Mask and drain
//! parent interrupts before changing ownership.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `save` | samsung_pinctrl_probe |
//! | configure | `configure`, `sleep`, `apply`, `matches` | samsung_pinmux_setup, samsung_pinconf_set |
//! | start | `interrupt` | exynos_irq_set_type, exynos_eint_flt_config |
//! | run | `get`, `set`, `set_direction`, `take_irq` | samsung_gpio_chip, exynos_irq_ack |
//! | stop | `Retention::suspend` | samsung_pinctrl_suspend_dev |
//! | run | `Retention::pending`, `Retention::resume` | samsung_pinctrl_resume_dev |
//! | stop | `mask`, `restore` | disable IRQ and return pad |
//!
//! ## Wiring it into a kernel
//!
//! Resolve an OF bank and index with [`Group::named`]. Set up input
//! before configuring its interrupt. Dispatch wake lines by individual
//! parent IRQ, ordinary GPIO interrupts via [`IrqHandle::service`].
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "exynos-pinctrl";
pub mod ctrl;
pub mod error;
pub mod pins;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, IrqHandle, Mode, Settings, SleepMode, Snapshot, suspend};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use pins::{Group, Pin};
