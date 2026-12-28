//! Qualcomm PCIe root port with its PHY sequence and state manager, as in
//! the SM8850.
//!
//! ## Layers
//!
//! [`wire`] checks the board's programs and computes hash entries and
//! performance levels. [`regs`] describes the wrapper (PARF), the core's
//! configuration space (DBI), its translation unit and the two PHY
//! registers the port uses. [`ctrl`] owns requests and lifetime, `setup`
//! the reset, PHY and training sequence, [`bus`] configuration space,
//! [`power`] link power, speed changes and the hand-over to the state
//! manager, and [`irq`] the global interrupt.
//!
//! ## Who owns what
//!
//! One [`Controller`] per root port. The caller owns mappings, the board
//! data from the device tree, the CESTA resource manager, the PHY's power
//! domain, pins, reset lines, the interrupt translation service and the
//! IOMMU. The PCI core owns enumeration, BARs, MSI programming and the
//! endpoint's saved configuration.
//!
//! ## Concurrency contract
//!
//! One owner. [`IrqHandle`] alone may run beside it, and only while the
//! port is powered and not handed over. Requests must be idempotent: a
//! cancelled one may already have taken effect. After dropping a future
//! call [`Controller::stop`], which repeats every uncertain request.
//!
//! ## Lifecycle
//!
//! | Phase | Operation |
//! |---|---|
//! | attach | [`Controller::new`] checks settings without I/O |
//! | handoff, reset, configure | [`Controller::start`] ignores the firmware's link, resets and trains |
//! | run | [`Controller::bus`], [`Controller::set_link_power`], [`Controller::set_speed`] |
//! | sleep | [`Controller::hand_over`] and [`Controller::take_back`], or stop and start |
//! | stop | [`Controller::stop`] |
//! | recover | [`Controller::recover`], or [`Controller::release_removed`] after isolation |
//!
//! ## Wiring it into a kernel
//!
//! Read `qcom,phy-sequence` and the `qcom,pcie-sm-*` words from the device
//! tree into [`PhySequence`] and [`Sequencer`]. Answer
//! [`Request::Performance`] by voting [`Performance::levels`] for the
//! port's hardware voter in the PCIe resource manager and committing them,
//! with the interconnect vote for the same state. Start the port,
//! enumerate through [`pci::Controller`] over [`Bus`], restore a saved
//! endpoint after each restart, then allow link power states.
#![no_std]
#![forbid(unsafe_code)]

pub mod bus;
pub mod ctrl;
pub mod error;
pub mod irq;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod setup;
pub mod wire;
pub use bus::Bus;
pub use ctrl::{
    Config, Controller, Equalization, Request, Reset, Resource, State, Timeouts, Windows,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use pci::wire::{aspm::LinkState, pcie::LinkSpeed, pcie::LinkStatus};
pub use power::Threshold;
pub use wire::{Ltssm, Performance, PhySequence, Sequencer, StreamEntry};

/// Diagnostic component name.
pub const DEVICE: &str = "qcom-pcie";
