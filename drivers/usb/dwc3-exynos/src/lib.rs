//! Exynos9 DWC3 integration and connector ownership.
//!
//! ## Layers
//!
//! [`wire`] models the core revisions, connector allocation and host
//! handoff. [`regs`] describes the integration-specific DWC3 controls.
//! [`topology`] folds USB descriptors into host power policy. [`ctrl`]
//! sequences role changes, retention and PHY sharing.
//!
//! ## Who owns what
//!
//! The caller serializes this wrapper with the DWC3 core, xHCI,
//! gadget, Type-C manager, combo PHY and DisplayPort source. Each
//! [`Request`] delegates one bounded operation to that caller. DWC3 and
//! xHCI own all DMA and child interrupts. The PHY owns the crossbar,
//! transmitter tuning, remote wake assistance and wake interrupts.
//!
//! ## Concurrency contract
//!
//! No separate IRQ on the wrapper. Defer role changes while suspended.
//! Acknowledge a request only after its effects are visible. Reject it
//! with the old state intact. A cancelled request has the same contract.
//! Finish [`Controller::stop`] after interrupting a transition. Keep
//! child transfers stopped during power, PHY and mode changes.
//!
//! ## Lifecycle
//!
//! | Phase | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates without I/O |
//! | handoff | [`Signals::role`], [`Route::resolve`] |
//! | reset | [`Controller::start`] votes power and starts the PHY |
//! | configure | identify core, select role and configure link timings |
//! | start / stop | [`Controller::switch`], [`Controller::stop`] |
//! | recover | retry stop or [`Controller::release_removed`] after isolation |
//!
//! ## Wiring it into a kernel
//!
//! Map the whole DWC3 aperture. Set the DMA masks before allocating
//! children. Supply a bounded provider for clocks, isolation, PHY and
//! transport operations. Use [`Route::effective`] for each core start.
//! Reserve the DP assignment here before configuring the PHY for DP.
//! End the display link before giving up its assignment. Forward host
//! topology changes to [`Controller::ports`] and suspend the children
//! through [`Controller::suspend`]. For live offloaded audio, leave USB
//! running across CPU sleep with [`Controller::park_host`] instead.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod setup;
pub mod topology;
pub mod wire;

pub use ctrl::{Config, Controller, Flags, Request, Resource, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use topology::{Peripheral, Port, Topology, Wake};
pub use wire::{DMA_BITS, Host, Role, Route, Signals, Usb, Version};

/// Component label for diagnostics.
pub const DEVICE: &str = "dwc3-exynos";
