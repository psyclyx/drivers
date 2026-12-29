//! # halos-qcom-pdphy
//!
//! Qualcomm QPNP USB Power Delivery PHY over SPMI.
//!
//! ## Layers
//!
//! [`usb_pd`] owns packet bytes. [`wire`] covers PHY registers, IRQ
//! lines and transmit control. [`ctrl`] owns the single shared engine.
//!
//! ## Who owns what
//!
//! The caller supplies VDD, CC and VCONN control, port policy and
//! routing of the SPMI interrupts. The driver owns both buffer tokens.
//!
//! ## Concurrency contract
//!
//! Take and acknowledge the individual latched lines on the SPMI
//! arbiter. Forward their bits to the serialized worker. Use either
//! [`Controller::submit`] with [`Controller::on_irq`] or the bounded
//! [`Controller::send`] wrapper. Drain received data before transmitting.
//! No hard IRQ accesses the SPMI bus.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | pdphy_probe |
//! | handoff/reset | `start` | pd_phy_open |
//! | configure | `configure` | pd_phy_update_roles, pd_phy_update_frame_filter |
//! | start | `submit`, `send` | pd_phy_write, pd_phy_signal |
//! | run | `on_irq`, `receive` | pdphy_msg_rx_irq, pdphy_sig_rx_irq_thread |
//! | stop | `stop` | pd_phy_close |
//! | recover | `start` | reinitialize both windows |
//!
//! ## Wiring it into a kernel
//!
//! Bind [`policy::Link`] to a [`charger::pd::Lines`] provider for
//! contract negotiation. Configure power and route IRQs before starting. Flush old parent
//! events on restart. On hard reset, discard the contract, restore the
//! power path and call `configure` to re-enable reception. On loss of
//! power, timeout or cancellation during a write, mask IRQs, stop,
//! restore power as needed and start again before resuming traffic.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pdphy";
pub mod ctrl;
pub mod error;
pub mod policy;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Filter, Irq, Report, Tx};
