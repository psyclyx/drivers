//! # halos-qcom-llcc
//!
//! Qualcomm last level cache controller (LLCC), register layout 6.0:
//! Canoe (SM8850).
//!
//! ## Layers
//!
//! [`regs`] has the three register maps. [`mod@slice`] packs what a slice of
//! the cache may do into its attribute words, and [`table`] lists the
//! slices of the chip. [`ctrl`] programs them and switches them on and
//! off. [`edac`] reads ECC errors, [`pmu`] counts reads per CPU.
//!
//! ## Who owns what
//!
//! | Value | Windows | Context |
//! |---|---|---|
//! | [`Controller`] | bank 0, both broadcast windows | control |
//! | [`Edac`] | every bank, OR broadcast | interrupt or poll |
//! | [`Pmu`] | the counter block of the memory network | per CPU sample |
//!
//! The clients of the cache (GPU, camera, display, ..) own the slice id
//! that they put into their transactions. The controller counts how many
//! of them hold a slice.
//!
//! ## Concurrency contract
//!
//! One owner changes slices. ECC and counters touch other registers and
//! can run beside it. An [`Edac`] clears errors in all banks at once, so
//! only one may exist.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | qcom_llcc_probe |
//! | start | `start` | qcom_llcc_cfg_program, _qcom_llcc_cfg_program_v6 |
//! | run | `activate`, `deactivate`, `stale_*` | llcc_slice_activate, llcc_configure_staling_mode |
//! | recover | `start` again | - |
//!
//! ## Wiring it into a kernel
//!
//! Read the cache fuses from socinfo, take [`table::canoe`], and start
//! before any client can use its slice. There is no stop: the firmware
//! and the other processors use the cache too.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-llcc";
pub mod ctrl;
pub mod edac;
pub mod error;
pub mod pmu;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod slice;
pub mod table;
pub use ctrl::{Config, Controller, Detected, State, Timeouts, Windows};
pub use edac::{Edac, Errors, Report};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use pmu::Pmu;
pub use slice::{Flags, Slice};
