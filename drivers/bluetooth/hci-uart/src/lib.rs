//! Bluetooth H:4 over a [`uart::Uart`].
//!
//! ## Layers
//!
//! [`wire`] validates HCI framing, HCD and EDL images. [`ibs`] owns
//! in-band sleep arbitration. [`ctrl`] performs setup, with vendor
//! commands and power sequencing in [`bcm`] and [`qca`]. [`transport`]
//! implements [`bt_hci::Transport`] and runtime power management.
//!
//! ## Who owns what
//!
//! The host supplies the already muxed UART and GPIO lines, authenticated
//! firmware and two staging slices. A [`Controller`] retains partial
//! packets, pending TX tokens and the handshake state. A [`Port`] borrows
//! it and the running UART for the host's service loop. The payload reader
//! copies an outgoing mapped [`hw::Segment`] into staging on submission.
//! No DMA addresses are dereferenced here.
//!
//! ## Concurrency contract
//!
//! One owner polls the port from the receive loop and services timer
//! deadlines. The serial provider handles FIFO interrupts. Host-wake and
//! time-sync edges are handed to the power owner by the platform.
//! Separate power, host-stack and data operations on a port are serialized.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | hci_uart_register_device |
//! | power | [`bcm::Power`], [`qca::Power`] or `qcom-wcn-power` | nitrous_rfkill_set_power or qca_regulator_init |
//! | share | [`Controller::probe_peripheral`] and [`Controller::load_peripheral`], WCN786x only | not in Linux |
//! | identify | [`Controller::probe_bcm`], [`Controller::probe_qca`] or [`Controller::probe_wcn`] | btbcm_initialize or qca_read_soc_version |
//! | configure | [`Controller::load_bcm`], [`Controller::load_qca`], [`Controller::load_wcn`] or [`Controller::start`] | bcm_setup, qca_setup or h4_open |
//! | start | [`Controller::port`] and [`bt_hci::Control::open`] | hci_uart_open |
//! | suspend | [`Port::suspend`] and [`Port::resume`] | bcm_suspend_device or qca_suspend |
//! | stop | [`bt_hci::Control::close`], power off. [`Port::shutdown`] on WCN7850 and later | hci_uart_close, qca_hci_shutdown |
//! | recover | [`Controller::after_reset`] | cold reset after transport failure |
//!
//! ## Wiring it into a kernel
//!
//! Configure pins and providers before power-on. Probe the powered
//! device, select images from its reported revision and finish setup.
//! Construct HCI control with the detected quirks. Pass a port into the
//! ordinary HCI host core for init, commands and data. Drive receive
//! service on UART interrupts and at [`Port::deadline`]. After cancelled
//! setup, power-cycle before [`Controller::after_reset`] and reprobe.
//! A close leaves firmware running so the HCI core can reopen the link.
#![no_std]
#![forbid(unsafe_code)]

/// Diagnostic label.
pub const DEVICE: &str = "hci-uart";
pub mod bcm;
pub mod ctrl;
pub mod error;
pub mod ibs;
#[cfg(kani)]
mod proofs;
pub mod qca;
pub mod transport;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Identity, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use transport::{NoWake, Port, Wake, command_only};
