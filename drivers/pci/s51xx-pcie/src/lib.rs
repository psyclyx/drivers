//! Samsung S51xx modem PCI Express endpoint.
//!
//! ## Layers
//!
//! [`wire`] resolves the doorbell aperture, message coding and MSI
//! routing. [`ctrl`] manages PCI setup, posted writes, retained state
//! and link fault policy. [`regs`] is relative to the selected
//! doorbell dword within BAR0.
//!
//! ## Who owns what
//!
//! The host owns PCI discovery, BAR assignment, the endpoint mapping,
//! L1 substates, MSI allocation and DMA containment. The controller
//! owns a BAR0 handle, the boot and runtime PCI snapshots and any
//! uncertain outbound notification. It borrows the same function's
//! [`hw::PciConfig`] for each operation.
//!
//! ## Concurrency contract
//!
//! Serialize controller and PCI configuration calls. Route incoming
//! host MSI messages through [`IrqHandle::take_irq`] after the host
//! bridge acknowledges them. Pass the result to [`Controller::on_irq`].
//! Mask and synchronize delivery before endpoint or root-port sleep.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`], [`Controller::start`] | s51xx_pcie_probe, first_save_s51xx_status |
//! | doorbell | [`Controller::ring`], [`Controller::send`] | s51xx_pcie_send_doorbell_int |
//! | sleep | [`Controller::save`], [`Controller::suspend`] | s51xx_pcie_save_state |
//! | wake | [`Controller::restore`], [`Controller::resume`] | s51xx_pcie_restore_state |
//! | recover | [`Controller::event`] | s51xx_pcie_event_cb |
//! | release | [`Controller::stop`] | s51xx_pcie_remove |
//!
//! ## Wiring it into a kernel
//!
//! Explicitly identify the modem function. The vendor ID alone also
//! matches unrelated endpoints. Assign its BAR and conventional MSI
//! vectors with the PCI bus owner. Map BAR0 starting at its first byte.
//! Preserve all assignments and IOMMU mappings across D3. The host
//! supplies D-state transitions and keeps vectors masked until link
//! recovery and any pending message reconciliation finish.
//!
//! linux: `radio/samsung/s5400/{s51xx_pcie,modem_ctrl_s5100}.c`.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, DState, Event, Recovery, Restore, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use wire::{Doorbell, Irq, IrqHandle, Source};

/// Name used in lifecycle events.
pub const DEVICE: &str = "s51xx-pcie";
