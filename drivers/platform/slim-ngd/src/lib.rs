//! Qualcomm SLIMbus next-generation device (NGD) satellite.
//!
//! ## Layers
//!
//! [`regs`] and [`irq`] address one hardware satellite. [`wire`] encodes
//! core and satellite messages. [`queue`] transfers them through PIO
//! or BAM. [`power`] handles the remote manager's QMI power contract.
//! [`ctrl`] implements [`slimbus::Bus`] and [`slimbus::Manager`].
//!
//! ## Who owns what
//!
//! The platform supplies the SLIMbus component MMIO, a connected
//! [`ipc::Packet`] to the SLIMBUS QMI service, clock and power-domain
//! prerequisites and optionally a remotely initialized [`dma::bam::Engine`].
//! The DSP manages the bus. The controller owns one NGD's registers,
//! message buffers, transaction IDs and active power vote. The client
//! owns its logical addresses, channel reservations and audio data path.
//!
//! ## Concurrency contract
//!
//! Serialize service and message operations with one mutable controller
//! borrow. During a polled operation leave NGD interrupt acknowledgement
//! to that operation. At idle, a separate [`IrqHandle`] can capture and
//! acknowledge a snapshot. Deliver it to [`Controller::on_irq`] before
//! further service. Mask and synchronize interrupts before shutdown,
//! suspension and remote restart.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | ngd_slim_probe |
//! | handoff | [`Power::acquire`], [`Identity::read`] | msm_slim_qmi_init |
//! | configure and start | [`Controller::start`] | ngd_slim_power_up, ngd_slim_setup |
//! | run | [`slimbus::Bus`], [`slimbus::Manager`] | ngd_xfer_msg, ngd_allocbw |
//! | power | [`Controller::suspend`], [`Controller::resume`] | ngd_slim_runtime_suspend, ngd_slim_resume |
//! | stop | [`Controller::stop`] | ngd_slim_remove |
//! | recover | [`Controller::drain`] or [`Controller::after_reset`] | ngd_dom_down, ngd_dom_up |
//!
//! ## Wiring it into a kernel
//!
//! Set up a QRTR port bound to the DSP's SLIMBUS service. Select [`Pio`]
//! for register messages or [`Queues`] for a BAM pipe pair. To discover
//! the pair before constructing the engine, use [`Power::acquire`],
//! [`Identity::read`] and [`Controller::with_power`]. Start, resolve
//! peripheral functions, then use the SLIMbus client and stream APIs.
//! A suspended controller retains all DMA ownership. Stop successfully
//! before freeing mappings or changing the remote server. After SSR
//! isolate the bus masters before reclaiming any storage.
//!
//! linux: `drivers/slimbus/{slim-msm-ngd,slim-msm,qcom-ngd-ctrl}.c`.
#![no_std]
#![forbid(unsafe_code)]

/// Controller diagnostic label.
pub const DEVICE: &str = "slim-ngd";
pub mod ctrl;
pub mod error;
pub mod irq;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
mod transaction;
pub mod wire;
pub use ctrl::{Config, Controller, Resume, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use power::{Power, Suspend};
pub use queue::{Mailbox, Pio, Queues, Receiver};
pub use regs::{Identity, Pipes};
pub use wire::{Dialect, Frame};
