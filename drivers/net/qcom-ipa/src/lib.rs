//! # halos-qcom-ipa
//!
//! Application processor driver for Qualcomm IPA 4.11 and 5.5. Supports caller-assigned IPA endpoints and GSI 2.11 or 5.x queues. [`Controller::versioned`] selects the 5.5 registers, and [`v5`] and [`sm8850`] hold its hardware tables and the assignments of the SM8850.
//!
//! ## Layers
//!
//! [`regs`] defines registers, [`memory`] the SRAM contract and [`endpoint`] packet processing fields. [`Controller`] coordinates the AP registers, microcontroller and default route. [`ipa`] supplies immediate command and packet formats. [`qcom_gsi`] owns channel and event ring lifetimes.
//! [`modem`] supplies the connected client, host service, checked uplink
//! filter compiler, power query lines and modem restart. [`external`]
//! binds GSI external rings to endpoint controls. [`smmu`] verifies
//! the shared modem filter allocation and context-bank mappings.
//! [`pm`] coordinates client clock and interconnect demands.
//!
//! ## Who owns what
//!
//! Provide separate core, local SRAM and GSI mappings. The embedding owns all clocks, interrupts, IOMMU domains and firmware loading. Keep DMA addresses stable and preserve the GSI and IPA memory contracts through teardown.
//!
//! ## Concurrency contract
//!
//! Use one control owner and one owner per queue. A separate interrupt handler can take [`Irq`] snapshots with [`IrqHandle`] and pass them to [`Controller::on_irq`]. Exclude that handler during waits that poll the same interrupts.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | ipa_probe |
//! | Configure | [`Controller::configure`] | ipa_config |
//! | Boot firmware | [`Controller::handoff`] | ipa_setup |
//! | Command tables | [`Controller::initialize`] | ipa_table_setup |
//! | Modem service | [`modem::Link::wait`] | ipa_qmi_ready |
//! | Default route | [`Controller::start`] | ipa_endpoint_default_route_set |
//! | Modem restart | [`modem::recovery::Recovery::finish`] | ipa_modem_crashed |
//! | Runtime PM | [`Controller::suspend`], [`Controller::resume`] | ipa3_suspend_apps_pipes |
//! | Quiesce | [`Controller::quiesce`] | ipa_teardown |
//! | Disable | [`Controller::shutdown`] | ipa_deconfig |
//!
//! ## Wiring it into a kernel
//!
//! Program AP limits before starting the trusted image. Acquire GSI and hand off the IPA endpoints, then enable command DMA and initialize local memory. Post LAN receive buffers before installing the default route. Stop producers and drain aggregates before releasing GSI resources. Retain DMA after an uncertain transition until shutdown or a confirmed hardware reset.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-ipa";
pub mod command;
pub use command::Commands;
mod config;
mod ctrl;
pub mod data;
pub mod endpoint;
pub mod external;
pub use data::{Buffer, Data, Delivery, Fragment, Frame};
mod error;
mod irq;
pub mod memory;
pub mod modem;
pub mod monitor;
pub mod pm;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod row;
pub mod sm8850;
pub mod smmu;
pub mod statistics;
pub mod tables;
pub mod uc;
pub mod v5;
pub use config::{Bus, Config, Delay, Fabric, Limit, Owner, Pipe, Resources, Retries, Timeouts};
pub use ctrl::{Controller, State, Tuple};
pub use endpoint::{Direction, Endpoint, Rx, Tx};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle, Notifications};
pub use memory::{Area, Detected, Layout, Partition};
pub use row::Version;
