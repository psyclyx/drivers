//! # halos-qcom-pmic-telemetry
//!
//! Records that Qualcomm PMIC firmware keeps in shared memory pages (SDAM):
//! the power of each rail, the current of the AMOLED panel, a histogram
//! of the battery temperature and the rails that ran into a limit.
//! linux: drivers/powercap/qcom/qti_power_telemetry.c,
//! drivers/hwmon/qti_amoled_ecm.c, drivers/hwmon/qti_btl.c,
//! drivers/regulator/qti-ocp-notifier.c.
//!
//! ## Layers
//!
//! [`power`], [`panel`], [`battery`] and [`rails`] are independent. Each
//! decodes one record. All but the last have a controller with a state.
//!
//! ## Who owns what
//!
//! The caller owns the SPMI adapters and the interrupts. Each controller
//! owns its pages. The PMIC firmware writes them at the same time.
//!
//! ## Concurrency contract
//!
//! Serialize the calls of one controller. Call from thread context, because
//! every call waits for SPMI. There is no DMA.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qpt_hw_device_probe, qti_amoled_ecm_probe, qti_btl_probe |
//! | start | `start` | qti_qpt_start_stop_telemetry, amoled_ecm_enable, btl_config |
//! | interrupt | `update`, `overflow`, `collect` | qpt_sdam_irq_handler, qpt_sdam_overflow_irq_handler, sdam_full_irq_handler |
//! | stop | `stop` | qti_qpt_start_stop_telemetry, amoled_ecm_disable, btl_disable_logging |
//! | recover | `stop`, `start` | the same |
//!
//! ## Wiring it into a kernel
//!
//! Route the data interrupt to `update`, the overflow interrupt to
//! `overflow` and each panel page interrupt to `collect` with its index.
//! Read the battery record whenever it is wanted. Read the rail events at
//! the start and after each of their two interrupts.
#![no_std]
#![forbid(unsafe_code)]
pub mod battery;
pub mod error;
pub mod panel;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod rails;
use error::bus;
pub use error::{Error, Fault, Invalid, Result, Unsupported};
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pmic-telemetry";

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No transfers.
    New,
    /// Partial update. Only `stop` is accepted.
    Changing,
    /// The firmware records.
    Running,
    /// Recording off.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Running => Running,
        Stopped => Stopped,
    }
}
/// Write a setting and check that the page kept it.
pub(crate) async fn set<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    register: u8,
    value: u8,
) -> Result<()> {
    if page
        .update_checked(b, h, register, 0xff, value)
        .await
        .map_err(bus)?
    {
        Ok(())
    } else {
        Err(Fault::Latch(register).into())
    }
}
/// Read any length in transfers of eight bytes.
pub(crate) async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    mut register: u8,
    data: &mut [u8],
) -> Result<()> {
    for chunk in data.chunks_mut(8) {
        page.read(b, h, register, chunk).await.map_err(bus)?;
        register = register.wrapping_add(8);
    }
    Ok(())
}
