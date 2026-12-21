//! Samsung S5910 SPMI clock buffer.
//!
//! ## Layers
//!
//! [`regs`] checks the SPMI register ranges. [`ctrl`] verifies each
//! write, runs ordered programs and implements [`clock::Provider`].
//!
//! ## Who owns what
//!
//! The host owns board-specific register values, sequencing delays,
//! SPMI adapter, supply rails and consumers. One [`Controller`] owns
//! the last completed program and the first unverified step.
//!
//! ## Concurrency contract
//!
//! Serialize state changes with the hardware owner. Each program step
//! is an idempotent write to a readable setting. Recover an interrupted
//! SPMI adapter before [`Controller::resume`] or any other transaction.
//! Keep the bus and supplies available through shutdown.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | s5910_probe |
//! | observe | [`Controller::low_power_mode`] | s5910_check_lpm_mode |
//! | enable | [`Controller::turn_on`] | s5910_turn_on_sequence |
//! | restart | [`Controller::restart`] | gpio_power_off_cp_with_s5910_on |
//! | disable | [`Controller::shutdown`] | s5910_shutdown_sequence |
//! | recover | [`Controller::resume`], [`Controller::after_reset`] | retry or reset |
//!
//! ## Wiring it into a kernel
//!
//! Supply two validated programs and a slave ID. Call [`Controller::restart`]
//! while the modem is held in reset on subsequent power cycles. At system
//! shutdown stop consumers before [`Controller::shutdown`]. Alternatively,
//! use the single gate through [`clock::Manager`] and let its last vote
//! release the clock. This device has no IRQ or DMA.
//!
//! linux: `drivers/misc/s5910/s5910.c` and
//! `radio/samsung/s5400/modem_ctrl_s5100.c`.
#![no_std]
#![forbid(unsafe_code)]
/// Device name.
pub const DEVICE: &str = "s5910";
pub mod ctrl;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, Observation, Pending, Power, Retries, State, Step, Timeouts};

hw::errors! {
    /// Host request errors.
    pub enum Invalid {
        /// A four-bit slave ID is required.
        Slave(u8)=>"S5910 slave {}",
        /// Both programs must contain at least one step.
        Empty=>"S5910 empty program",
        /// Access outside the documented register windows.
        Register(u16)=>"S5910 register {:#06x}",
        /// No incomplete program.
        State=>"S5910 state",
        /// Zero clock rate.
        Rate=>"S5910 zero rate",
    }
    /// Unavailable hardware features.
    pub enum Unsupported{
        /// The fixed reference cannot guarantee this minimum.
        Rate(u64)=>"S5910 clock rate {}",
    }
    /// Transport and verification failures.
    pub enum Fault{
        /// Adapter failure with register address.
        Access(u16,hw::Kind)=>"S5910 register {:#06x} ({:?})",
        /// Verification mismatch with expected and actual bytes.
        Mismatch{register:u16,expected:u8,actual:u8}=>"S5910 register {register:#06x} expected {expected:#04x}, got {actual:#04x}",
    }
}
