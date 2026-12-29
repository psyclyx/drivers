//! # halos-qcom-qg
//!
//! Qualcomm PMIC5 QG battery monitor with the 5 A and 10 A current paths.
//!
//! ## Layers
//!
//! [`wire`] converts signed samples and encodes acquisition settings.
//! [`parallel`] selects the additional shunt and accounts for old samples.
//! [`profile`] translates acquisition and sleep parameters.
//! [`ctrl`] owns the measurement engine and FIFO. [`sdam`] handles the
//! optional retained pack state. [`lut`] interpolates temperature-dependent
//! profiles and [`boot`] selects a starting percentage. [`charge`] integrates
//! measured discharge and supports a single OCV curve. [`soc`] computes
//! monotonic gauge and displayed percentages for qualified estimates.
//! [`learning`] tracks charge excursions, cycle counts and learned capacity.
//! [`remaining`] estimates time to full and empty.
//!
//! ## Who owns what
//!
//! The platform owns battery identity and temperature, pack profiles,
//! charge policy, the RTC and storage ownership. One controller has
//! exclusive access to each QG page including its master hold latch.
//!
//! ## Concurrency contract
//!
//! Service QG interrupts through the SPMI worker. Read [`Controller::events`]
//! once per pass because STATUS2 is sticky. Drain a completed FIFO before
//! the next update. Acknowledge parent interrupts through the arbiter.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qpnp_qg_probe |
//! | pulse budget | `flash_supply` | qg_sdam_read, qg_get_battery_current |
//! | handoff | `start` | qg_hw_init |
//! | configure | `configure`, `thresholds` | qg_update_fifo_length, qg_vbat_thresholds_config |
//! | start | `latest`, `average` | qg_get_battery_voltage, qg_get_ibat_avg |
//! | initialize | `boot::Limits::estimate` | qg_determine_pon_soc |
//! | estimate | `lut::Ocv::soc`, `lut::Capacity::nominal_uah` | lookup_soc_ocv, qg_get_nominal_capacity |
//! | run | `fifo`, `snapshot`, `esr` | qg_process_fifo, qg_process_rt_fifo, qg_esr_estimate |
//! | handoff | `parallel`, `retime` | process_rt_fifo_data, qg_config_s2_state |
//! | sleep | `suspend`, `resume` | process_suspend, process_resume |
//! | reset | `reset`, `wait_ready` | qg_reset, qg_handle_battery_insertion |
//! | stop | `stop` | release holds and leave sampling active |
//! | recover | `start` | clear abandoned holds and identify again |
//!
//! ## Wiring it into a kernel
//!
//! Supply the SPMI function pages independently. Capture pending FIFO
//! data before reconfiguring. Only request ESR pulses when permitted
//! by pack state and charging policy. On battery removal discard the
//! integration state and invalidate any retained state for that pack.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qg";
pub mod boot;
pub mod charge;
pub mod ctrl;
pub mod error;
pub mod learning;
pub mod lut;
pub mod parallel;
pub mod profile;
#[cfg(kani)]
mod proofs;
pub mod remaining;
pub mod sdam;
pub mod soc;
pub mod wire;
pub use ctrl::{Config, Controller, Events, Origin, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use sdam::{Record, Storage};
pub use wire::{Batch, Esr, Range, Sample, Sampling, SleepConfig};
