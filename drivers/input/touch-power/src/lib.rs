//! GPIO and supply control for touchscreen panels.
//!
//! ## Layers
//!
//! [`Controller`] implements the electrical part of the
//! [`touch::power::Session`] sequence through a borrowed [`Port`].
//! [`IrqHandle`] translates raw attention samples without access to the
//! worker. See [`gpio::Interrupt`] for pin controller semantics.
//!
//! ## Who owns what
//!
//! The host supplies a GPIO bank or bank pair, one [`regulator::Level`]
//! provider per requested rail, pin states and a parent IRQ drain. Bind
//! the same resources on every call. The controller remembers which
//! votes may be active across cancellation. Reconcile any shared upstream
//! managers before retrying.
//!
//! ## Concurrency contract
//!
//! Serialize transitions against report transfers. The drain operation
//! must synchronize already running handlers and retire queued events.
//! It must not need the locks held by the transition. Only sample the
//! detached IRQ handle from interrupt context.
//!
//! ## Lifecycle
//!
//! | Operation | API |
//! | --- | --- |
//! | Validate connections | [`Controller::new`] |
//! | Bind buses | [`Controller::port`] |
//! | Start or restore | [`touch::power::Session::start`] |
//! | Suspend or wake | [`touch::power::Session::suspend`], [`touch::power::Session::resume`] |
//! | Release or recover | [`touch::power::Session::stop`] |
//!
//! ## Wiring it into a kernel
//!
//! Set pad drive strengths and directions before use. A pin-state
//! callback can also update them on transitions. Program the GPIO
//! parent's route and priority in the host. A level source can reassert
//! after a GPIO acknowledgement. Drain the panel or mask the source and
//! complete the appropriate I/O barrier before deactivating the parent.
//! On Arm, pair the GIC acknowledge with the priority drop and, in split
//! mode, a separate deactivate. Service a high logical level returned by
//! the worker immediately. Coalesce a queued interrupt for the same
//! report and check the level again after consuming it.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "touch-power";

mod ctrl;
pub mod error;
pub use ctrl::{Config, Controller, Delivery, IrqHandle, Port, Rail, Reset, Source, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
#[cfg(kani)]
mod proofs;
