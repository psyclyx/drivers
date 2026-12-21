//! SPMI modem PMIC revision and warm-reset sequencer.
//!
//! ## Layers
//!
//! [`regs`] limits access to documented addresses. [`ctrl`] reads the
//! OTP version, issues reset commands and retains unfinished delays.
//!
//! ## Who owns what
//!
//! The host supplies the SID, OTP version register, warm-reset program
//! and SPMI bus. One [`Controller`] tracks an in-progress sequence
//! through the final settling interval. No register contents are cached.
//!
//! ## Concurrency contract
//!
//! Serialize every PMIC operation with modem power and reset handling.
//! Each configured command must tolerate the selected retry policy.
//! A dropped future can leave a write in doubt. Recover the adapter
//! first, then check [`Controller::state`] before proceeding.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | pmic_probe |
//! | observe | [`Controller::otp_version`] | pmic_get_otp |
//! | reset | [`Controller::warm_reset`] | pmic_warm_reset_sequence |
//! | recover | [`Controller::resolve`], [`Controller::resume`] | host resolves incomplete sequence |
//! | power cycle | [`Controller::after_reset`] | PMIC reset |
//!
//! ## Wiring it into a kernel
//!
//! Use an exclusive [`spmi::Spmi`] adapter on a worker. Keep the
//! modem in its reset window until [`State::Ready`]. The version
//! read and reset program are independent. The host owns the modem's
//! GPIO handshakes, policy on a missing version, clocks and rails.
//!
//! linux: `radio/samsung/s5400/cp_pmic.c` and `modem_ctrl_s5100.c`.
#![no_std]
#![forbid(unsafe_code)]
/// Device name.
pub const DEVICE: &str = "cp-pmic";
pub mod ctrl;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, Pending, Resolution, Retries, State, Step, Timeouts};
hw::errors! {
    /// Invalid configuration or call order.
    pub enum Invalid{
        /// Invalid slave identifier.
        Slave(u8)=>"CP PMIC slave {}",
        /// Missing reset program.
        Empty=>"CP PMIC empty sequence",
        /// Unsupported read or write.
        Register(u16)=>"CP PMIC register {:#06x}",
        /// Reset idle, active or pending resolution.
        State=>"CP PMIC state",
    }
    /// Hardware error.
    pub enum Fault{
        /// SPMI access failure with register address.
        Access(u16,hw::Kind)=>"CP PMIC register {:#06x} ({:?})",
    }
}
