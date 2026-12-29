//! # halos-smb1396
//!
//! Qualcomm SMB1396 divide-by-two charge pumps.
//!
//! ## Layers
//!
//! [`Controller`] serializes the primary and optional secondary across
//! one QPNP bus. [`wire`] handles current budgets and feedback.
//! [`taper`] emits charge-current votes one scheduled tick at a time.
//! [`secondary`] hands the pair to a charger that controls SMB_EN.
//! [`sensor`] owns TEMP pin multiplexing during measurements.
//!
//! ## Who owns what
//!
//! The platform provides logical slave IDs on an I²C PMIC bridge, hard
//! input limits and the calibrated ADC conversion. It controls the external
//! enable, upstream charger, negotiated budget, thermal interlocks, pack
//! limits and state-of-charge cutoff. Software permission to switch and
//! measured hardware status are separate.
//!
//! ## Concurrency contract
//!
//! Use one worker across both pumps and their shared ADC pin. Feed
//! latched lines to `on_irq` before clearing the parent domain. Quiesce
//! both converters with `stop` after interrupted writes. After a canceled
//! sample, `restore_sensor` releases the analog pin without interrupting
//! charge. Serialize suspend with the parent I²C bus.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | smb1398_div2_cp_parse_dt |
//! | handoff | `start` | smb1398_div2_cp_master_probe, smb1398_div2_cp_slave_probe |
//! | configure | `apply` | smb1398_div2_cp_ilim_vote_cb |
//! | start | `wait_switching` | smb1398_get_enable_status |
//! | sample | `measure`, `status` | smb1398_div2_cp_get_master_isns, smb1398_div2_cp_get_slave_isns |
//! | service | `on_irq`, `toggle` | smb1398_default_irq_handler, smb1398_toggle_switcher |
//! | sleep | `suspend`, `resume` | smb1398_suspend, smb1398_resume |
//! | stop | `stop` | smb1398_shutdown |
//! | recover | `stop`, `start` | quiesce, then reapply thresholds |
//!
//! ## Wiring it into a kernel
//!
//! Start with the external enable deasserted. Use `Request::for_path`
//! or a resolved vote. The separate input budget bounds the total DAC
//! settings after all trims. Pass a future returning an SMB1398-scaled
//! ADC result in millidegrees to `measure`. The ADC conversion begins
//! when that future is polled. Recover interrupted bus or ADC operations
//! before using their respective adapters again.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
mod device;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod secondary;
pub mod sensor;
pub mod taper;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use sensor::{Measurement, Sensor};
pub use wire::{Irq, Limits, Path, Plan, Request, Status};
/// Converter in the pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pump {
    /// Main switcher.
    Primary,
    /// Parallel switcher.
    Secondary,
}
/// Diagnostic name.
pub const DEVICE: &str = "smb1396";
