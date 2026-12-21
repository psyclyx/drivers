//! Samsung external communications processor power controller.
//!
//! ## Layers
//!
//! [`pins`] translates logical GPIOs. [`ctrl`] owns the resumable
//! sequences for power, reset and PCIe. [`irq`] handles sideband
//! interrupts, suspend and voice-call policy. [`policy`] computes
//! directed speed changes. [`traffic`] combines protocol and queue
//! measurements for link and host resource requests. [`memory`] installs the selected shared
//! regions in a caller-owned IOMMU domain.
//!
//! ## Who owns what
//!
//! The caller supplies individual lines and polarity, bounded providers
//! for [`Request`], modem images, memory grants, queue ownership and
//! interrupt masking. The controller retains its sequence cursor,
//! outstanding callback and absolute deadlines. It never owns a DMA
//! buffer or accesses PCI configuration itself.
//!
//! ## Concurrency contract
//!
//! Serialize the owner with all GPIO and provider changes. Mask and
//! drain interrupts before reset, link transitions and removal. Only
//! [`IrqHandle::take_irq`] samples a line on an interrupt path. Deliver
//! its result to [`Controller::on_irq`] and rearm at the requested
//! polarity. Quiesce sends through runtime sleep. After cancellation
//! resolve any [`Controller::pending`] request before [`Controller::resume`].
//!
//! ## Lifecycle
//!
//! | Stage | Operation | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`], [`Controller::configure`] | s5100_get_pdata |
//! | power | [`Controller::start`] | power_on_cp |
//! | handoff | [`Operation::Rom`], [`Operation::Boot`] | start_normal_boot, start_dump_boot |
//! | configure | [`Controller::online`] | complete_normal_boot |
//! | sleep | [`Controller::idle`], [`Operation::Wake`] | s5100_poweroff_pcie, s5100_poweron_pcie |
//! | recover | [`Operation::Reset`], [`Operation::Recover`] | power_reset_*_cp |
//! | release | [`Controller::stop`], [`Operation::Shutdown`] | power_off_cp, power_shutdown_cp |
//!
//! ## Wiring it into a kernel
//!
//! Bind the GPIO controller and its IRQ router. Implement the device
//! operations in a worker that also owns the clock and PMIC clients,
//! root bridge, endpoint, CPIF and mappings. The clients stay independent.
//! Use [`Controller::apply`] between shared-memory boot stages and for
//! runtime work. Every provider change commits on successful return.
//! Recover a failed provider before retrying its request. Resolve an
//! uncertain notification with the endpoint owner before replay.
//!
//! linux: `radio/samsung/s5400/modem_ctrl_s5100.c`, `modem_utils.c`,
//! `link_device_pcie_iommu.c` and `cpif_tp_monitor.c`.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
mod error;
pub mod irq;
pub mod memory;
pub mod pins;
pub mod policy;
#[cfg(kani)]
mod proofs;
pub mod traffic;
pub use ctrl::{
    Boot, Config, Controller, Flags, Function, Link, Operation, Request, Reset, Resources, State,
    Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Event, Irq, IrqHandle, Source, Work};
pub use pins::{Pins, Signal, Warm};
pub use policy::{Monitor, Policy, Sample, Speed};

/// Name used by diagnostics.
pub const DEVICE: &str = "s51xx-power";
