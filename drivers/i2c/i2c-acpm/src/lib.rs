//! Google ACPM Speedy PMIC access.
//!
//! ## Layers
//!
//! [wire] encodes requests. [Controller] exposes [i2c::I2c] for
//! register-indexed PMIC clients including atomic masked writes.
//!
//! ## Who owns what
//!
//! Bind a dedicated [ipc::Rpc] endpoint. The adapter selects a Speedy
//! channel and addresses each bank by its unshifted four-bit ID,
//! including zero. Firmware owns the bus, transfer timing and arbitration.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | acpm_mfd_bus_probe |
//! | run | `read`, `write` | exynos_acpm_bulk_read, exynos_acpm_bulk_write |
//! | run | `update` | exynos_acpm_update_reg |
//! | stop | `into_inner` | acpm_ipc_release_channel |
//!
//! ## Concurrency contract
//!
//! One outstanding command on a borrowed channel. Bulk requests over
//! eight bytes use several commands. After an interrupted write, check
//! the register state before retrying. Rebind after firmware reset.
//!
//! ## Wiring it into a kernel
//!
//! Bind the adapter to the PMIC's ACPM service and register its banks with
//! the local I²C clients. Submit work from a context that can wait for a
//! firmware reply. Dispatch the PMIC interrupt to that worker.
//!
//! linux: drivers/soc/google/acpm/acpm_mfd.c and drivers/i2c/busses/i2c-acpm.c.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
/// Diagnostic name.
pub const DEVICE: &str = "i2c-acpm";
