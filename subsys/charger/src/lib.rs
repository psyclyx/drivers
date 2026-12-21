//! Charger components and USB Power Delivery.
//!
//! ## Layers
//!
//! A [`Buck`] routes the selected [`Input`] to a battery charger or
//! direct path. A [`Pump`] owns converter protection and its feedback
//! loop. A [`Source`] programs a wired or wireless supply. A [`Gate`]
//! takes a hot or wet connector out of service. [`pd`] negotiates USB
//! source and sink contracts over a packet PHY. [`alt`] uses that same
//! port for DisplayPort discovery and mode changes.
//!
//! ## Who owns what
//!
//! The kernel supplies prequalified pack, source and cable limits,
//! physical switches, configuration, interrupt routing and storage.
//! All charging interfaces use microvolts, microamps and microwatts.
//! USB PD codecs use their native mV and mA. The owner of the battery
//! profile decides whether to charge and when to stop. [`Battery`]
//! records a source for pulse budgeting, with positive discharge
//! current. [`Pack`] uses positive charging current.
//!
//! ## Concurrency contract
//!
//! Use a single owner per power path and port. The bus parameter can
//! be one shared bus or a host context with a [`Projection`] per
//! provider. Serialize contract, mode and role changes with charger work.
//! Hardware protections stay enabled while software is asleep.
//!
//! ## Lifecycle
//!
//! Keep loads isolated until source discovery finishes. Program
//! converter protection, set the source, then enable the load. Reverse
//! the order on shutdown. If a change is cancelled or fails, quiesce
//! the devices and verify the physical path before any further charge.
//!
//! ## Wiring it into a kernel
//!
//! Bind a running PHY with [`pd::Port::worker`]. Route alerts to its
//! owner, service refresh deadlines and report detach immediately.
//! Use [`pd::Pps`] or a wireless receiver as the [`Source`] for a
//! converter. The traits do not own an executor or a bus lock.
//!
//! linux: `drivers/usb/typec/tcpm/tcpm.c`, `google_cpm.c`,
//! `google_dc_pps.c` and `ln8411_gbms_pps.c`.
#![no_std]
#![forbid(unsafe_code)]
pub mod alt;
mod error;
mod path;
pub mod pd;
mod projection;
pub mod secondary;
pub use projection::Projection;
#[cfg(kani)]
mod proofs;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use path::{
    Battery, Buck, Cycle, Envelope, Gate, GateMode, Input, Limits, Load, Mode, Pack, Phase, Point,
    Pump, Ratio, Reduction, Route, Source, Step,
};

/// Diagnostic label.
pub const DEVICE: &str = "charger";
