//! Samsung Exynos Gen3 PCIe root port and PHY.
//!
//! ## Layers
//!
//! [`wire`] covers addresses, link history and MSI messages. [`regs`]
//! describes DBI, the unrolled iATU and separate SoC blocks. [`ctrl`]
//! owns provider votes and link lifetime, [`phy`] owns calibration and
//! receiver measurements, [`atu`] owns translation and [`irq`] handles
//! INTx, fault and MSI interrupts. [`power`] covers link power and
//! directed changes. [`Bus`] supplies [`pci::ConfigSpace`] to the PCI core.
//!
//! ## Who owns what
//!
//! One [`Controller`] per root port. The caller owns mappings, physical
//! addresses, PCI resources, PHY reference clock, endpoint power,
//! IOMMU and protection configuration, interrupt routing and policy.
//! The separate PCI core owns enumeration, capabilities, endpoint BARs,
//! MSI programming and endpoint save/restore.
//!
//! ## Concurrency contract
//!
//! Serialize every access to the shared configuration window including
//! PCI enumeration. Stop traffic during link changes and mask and
//! synchronize physical IRQs before power loss. Only [`IrqHandle`] runs
//! in the interrupt handler. Deliver snapshots to the single owner.
//! Serialize MSI masking and allocation with the corresponding handler.
//! Resource operations must be bounded and idempotent. Reject requests
//! without changing the old resource state. A cancelled request may have
//! already taken effect. Finish [`Controller::stop`] before restarting.
//! This reasserts every uncertain resource in the shutdown direction.
//!
//! ## Lifecycle
//!
//! | Phase | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates all settings without I/O |
//! | handoff | [`Resource`] callback prepares access and asserts PERST# |
//! | reset | [`Controller::start`] votes power, calibrates and trains |
//! | configure | [`Controller::bus`], [`Controller::assign_bar`], [`Controller::allocate_msi`] |
//! | start / stop | [`Controller::suspend`], [`Controller::resume`], [`Controller::stop`] |
//! | recover | [`Controller::recover`] or [`Controller::release_removed`] after isolation |
//!
//! ## Wiring it into a kernel
//!
//! Provide [`Windows`] with native narrow configuration accesses. Use
//! device memory attributes with ordered MMIO. Supply per-port DMA and
//! message targets valid in the endpoint's address space. Meet PERST#
//! assertion and power sequencing in the provider. Train the link,
//! enumerate through [`pci::Controller`] and map assigned BARs using
//! [`Controller::memory`]. Bind endpoint interrupts with the leases'
//! [`MsiRange::message`] values. Quiesce bus masters and save endpoint
//! configuration before cutting power. On a cold resume restore it
//! before unmasking endpoint interrupts.
#![no_std]
#![forbid(unsafe_code)]

pub mod atu;
pub mod ctrl;
pub mod error;
pub mod irq;
pub mod phy;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod setup;
pub mod wire;
pub use atu::Bus;
pub use ctrl::{Config, Controller, Flags, Program, Resource, Retries, State, Timeouts, Windows};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Capture, Irq, IrqHandle, Pending};
use pci::wire::pcie::{LinkSpeed, LinkStatus};
pub use power::{LinkPower, Suspend};
pub use wire::{Aperture, Direction, History, Ltssm, Msi, MsiRange, Port, Profile, Region};

/// Diagnostic component name.
pub const DEVICE: &str = "exynos-pcie";
