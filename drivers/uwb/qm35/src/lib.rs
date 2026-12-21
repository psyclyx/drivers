//! Qorvo QM35 UWB peripheral on high-speed SPI.
//!
//! ## Layers
//!
//! [`link`] joins SPI and GPIO providers. [`wire`] describes STC
//! headers. [`ctrl`] owns the power sequence, and [`transport`]
//! arbitrates HSSPI reads, writes and the READY handshake.
//! [`client`] joins UCI responses, handles explicit packet retries and
//! paces application sends by session credits. [`diagnostic`] decodes logs
//! and crash reports. [`image`] checks update framing for the signed
//! [`rom`] protocol and optional second-stage [`updater`].
//!
//! ## Who owns what
//!
//! The host supplies a configured SPI engine, logical GPIO lines, power
//! votes, interrupts and all payload storage. This driver owns the STC
//! transaction state and any announced block until read or dropped.
//! The UWB host owns sessions, radio policy and application data.
//!
//! ## Concurrency contract
//!
//! Serialize calls on one controller. The interrupt path captures GPIO
//! sources and hands them to the bus owner. Keep an independent READY
//! edge counter if available. SPI transfer cancellation requires bus
//! recovery followed by reset. Keep power resources until stop succeeds.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | qm35_probe |
//! | power | [`Controller::start`], [`Controller::start_with`] | qm35_regulators_set, qm35_reset |
//! | identify | [`Controller::identify`] | qmrom_probe |
//! | update | [`Controller::program_for`], [`Controller::program`], [`Controller::abort_rom`] | qmrom_flash_fw |
//! | run | [`Controller::send`], [`Controller::poll`] | hsspi_tx, hsspi_pre_read, hsspi_rx |
//! | sleep | [`Controller::suspend_on`], [`Controller::suspend`], [`Controller::resume`] | qm35_pm_suspend, qm35_pm_resume |
//! | recover | [`Controller::reset`] | qm35_reset_sync |
//! | stop | [`Controller::stop`], [`Controller::stop_with`] | qm35_remove |
//!
//! ## Wiring it into a kernel
//!
//! Configure SS_IRQ as a level source, SS_READY as a rising edge and
//! EXTON as a falling edge. Apply line polarity in [`gpio::Line`].
//! Lend both adapters with [`Adapter`] for the entire operation.
//! Drain SS_IRQ before unmasking it. Configure the controller and the
//! host's session state again after reset.
//!
//! linux: `uwb/qorvo/qm35/qm35s/{qm35-spi,hsspi}.c`.
#![no_std]
#![forbid(unsafe_code)]

/// Device name for diagnostics.
pub const DEVICE: &str = "qm35";
pub mod client;
pub mod ctrl;
pub mod diagnostic;
pub mod image;
pub mod link;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod rom;
pub mod transport;
pub mod updater;
pub mod wire;
pub use ctrl::{Config, Controller, Rails, Retries, State, Timeouts};
pub use link::{Adapter, Irq, IrqHandle, Link, Pins};
pub use transport::Block;
pub use wire::{Layer, Offer};

hw::errors! {
    /// Bounded transport waits.
    pub enum Wait{
        /// SS_READY high and stable.
        Ready=>"QM35 SPI ready",
        /// UCI reply.
        Response=>"QM35 command response",
        /// DATA credits and transfer completion.
        Transfer=>"QM35 UCI data transfer",
        /// Boot loader reply.
        Rom=>"QM35 ROM response",
        /// Firmware ready for a chunk.
        Updater=>"QM35 update ready",
        /// SS_IRQ asserted.
        Output=>"QM35 output IRQ",
    }
    /// Caller and lifecycle errors.
    pub enum Invalid{
        /// Operation out of order.
        State=>"QM35 state",
        /// Invalid controller timing or SPI limit.
        Timing=>"QM35 timing",
        /// Required pins are missing or aliased.
        Wiring=>"QM35 wiring",
        /// Unconsumed read or command.
        Pending=>"QM35 outstanding operation",
        /// Size outside the wire representation.
        Length=>"QM35 block length",
        /// Insufficient host storage.
        Buffer=>"QM35 receive buffer",
        /// Invalid outgoing packet.
        Packet=>"QM35 packet",
        /// Authorized ROM identity no longer matches the selected target.
        Target=>"QM35 identity changed",
        /// Firmware format or structure.
        Image=>"QM35 update image",
    }
    /// Hardware or boot mode outside the supported protocol.
    pub enum Unsupported {
        /// ROM returned a different chip revision.
        Revision(u8)=>"QM35 revision {:#x}",
        /// No signed image target for this lifecycle state.
        Lifecycle(u32)=>"QM35 lifecycle {:#x}",
    }
    /// Hardware and peer errors.
    pub enum Fault{
        /// Host SPI failure.
        Spi(hw::Kind)=>"QM35 SPI ({:?})",
        /// GPIO failure.
        Gpio(hw::Kind)=>"QM35 GPIO ({:?})",
        /// Ambiguous regulator failure. Keep the provider until shutdown.
        Regulator(hw::Kind)=>"QM35 supply change ({:?})",
        /// Power vote failure.
        Supply(u8)=>"QM35 rail {:#x}",
        /// Malformed or rejected STC.
        Header(u32)=>"QM35 STC {:#x}",
        /// Bad UCI frame or response.
        Uci(uci::Error)=>"QM35 UCI ({:?})",
        /// Unexpected device state while an application session was active.
        Radio(u8)=>"QM35 radio status {:#x}",
        /// Session left the active state during transmission.
        Inactive(uci::session::State)=>"QM35 session became {:?}",
        /// Invalid upper layer payload.
        Layer(u8)=>"QM35 layer {}",
        /// Firmware controller protocol failure.
        Rom(u32)=>"QM35 ROM {:#x}",
        /// Explicit ROM certificate, image or command rejection.
        Rejected(u8)=>"QM35 ROM status {:#x}",
        /// Unrecognized or negative updater transport reply.
        Update(u32)=>"QM35 update {:#x}",
        /// Final signed update was rejected.
        Status(updater::Status)=>"QM35 updater status {:?}",
    }
}

fn spi_error(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Spi(k).into(),
    }
}
fn gpio_error(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Gpio(k).into(),
    }
}
