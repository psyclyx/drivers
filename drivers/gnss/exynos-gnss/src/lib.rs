//! Kepler GNSS, BETP over a word-wide SPI bus.
//!
//! ## Layers
//!
//! [`ctrl`] owns the two handshake lines, SPI timing and interrupt state.
//! [`queue`] provides [`ipc::Packet`] and [`ipc::Stream`] over caller
//! storage. The transfer payload is opaque to the kernel.
//!
//! ## Who owns what
//!
//! The host supplies a running [`spi::Words`] adapter, configured
//! [`gpio::Gpio`] lines, wake votes and buffers. This driver owns each
//! AP request from assertion through completion. Keep both adapters
//! powered for the operation.
//!
//! ## Concurrency contract
//!
//! One owner serializes operations. Capture and mask the level interrupt
//! with [`IrqHandle::take_irq`] and the platform interrupt controller.
//! Hand it to [`Controller::on_irq`] before starting another operation.
//! Timestamp a delayed IRQ with [`Irq::at`]. Keep the level masked during
//! SPI. Use [`Controller::receive_while`] or [`Queue::pump_while`] to
//! defer receiving more complete blocks when a transmit is waiting.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`], [`Controller::start`] | init_ctl_device |
//! | read | [`Controller::receive`] | rx_work |
//! | write | [`Controller::exchange`] | send_betp |
//! | sleep | [`Controller::suspend`], [`Controller::resume`] | GNSS2AP wake |
//! | recover | [`Controller::recover`] | send_betp, rx_work exit |
//! | release | [`Controller::stop`] | gnss_remove |
//!
//! ## Wiring it into a kernel
//!
//! Configure AP2GNSS as an initially inactive output and GNSS2AP as
//! a level-sensitive wake input. [`Controller::configure`] can set both
//! directions. Acquire a fresh [`Controller::irq_handle`] on each start.
//! With the parent masked and synchronized, use [`IrqHandle::arm`] and
//! [`IrqHandle::mask`] to manage GPIO delivery. Service pending work after
//! every transfer and after resume. Re-enable the interrupt after the
//! source drains. After cancellation restore the SPI engine to idle,
//! inspect [`Progress`] and call [`Controller::recover`]. A transfer
//! marked [`Tx::InFlight`] requires reconciliation with the peer.
//!
//! linux: `soc/google/gnssif_spi/{gnss_link_device,gnss_spi,gnss_keplerctl_device,gnss_io_device}.c`.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Pins, Progress, State, Timeouts, Tx};
pub use queue::{Pump, Queue, Request};

/// Device name for diagnostics.
pub const DEVICE: &str = "exynos-gnss";
/// SPI receive message size in bytes.
pub const BLOCK: usize = 64;
/// Maximum consecutive receive bytes per AP request pulse.
pub const BURST: usize = 2048;
/// Full-duplex exchange limit in bytes.
pub const MAX_TX: usize = 4096;

/// Padded transfer size for one application write.
/// linux: gnss_io_device.c misc_write and gnss_spi.h DEFAULT_SPI_TX_SIZE.
pub const fn padded(bytes: usize) -> Option<usize> {
    if bytes == 0 || bytes > MAX_TX {
        None
    } else {
        Some((bytes + 3) & !3)
    }
}

hw::errors! {
    /// Handshake deadline.
    pub enum Wait{
        /// Ready to transmit.
        Ready=>"GNSS2AP ready",
    }
    /// Caller or state errors.
    pub enum Invalid{
        /// Operation out of order.
        State=>"GNSS operation state",
        /// The queue still belongs to a previous start.
        Stale=>"GNSS stale queue",
        /// Shared or absent GPIO.
        Pins=>"GNSS pins",
        /// Unsupported SPI parameters or invalid timing.
        Timing=>"GNSS timing",
        /// Empty or oversized transmission.
        Length(usize)=>"GNSS transmit length {}",
        /// Receive destination too small.
        Buffer(usize)=>"GNSS needs {} bytes",
        /// Queue dimensions invalid.
        Queue=>"GNSS queue",
        /// No receive slot to reserve for a reply.
        Full=>"GNSS queue full",
        /// Work still pending.
        Pending=>"GNSS pending work",
        /// Unconfirmed transmit needs resolution.
        Uncertain=>"GNSS uncertain transmit",
    }
    /// Bus faults.
    pub enum Fault{
        /// SPI failure.
        Spi(hw::Kind)=>"GNSS SPI ({:?})",
        /// GPIO access failed.
        Gpio(hw::Kind)=>"GNSS GPIO ({:?})",
    }
}
