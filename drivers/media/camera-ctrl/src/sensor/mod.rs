//! Chip-aware camera control over I²C.
//!
//! Select a [Chip] using trusted hardware information. [Sensor::start]
//! checks its ID. Call [Sensor::after_reset] first when register or stream
//! settling intervals remain. Supply clocks, reset, a validated [Mode] and
//! the sensor's initialization writes. [Sensor::configure] programs the
//! mode and initial exposure while idle. Enable streaming and issue
//! monotonic frame updates from the frame worker. After a failed or
//! interrupted write call [Sensor::stop] and reinitialize the sensor.
//!
//! Register tables, routing, power sequencing, orientation and calibration
//! remain caller policy. No target address or mode table is built in.
use crate::{Register, Width};

mod chip;
mod control;
mod defect;
mod exposure;
mod gain;
mod output;
mod owner;
mod plan;
pub mod seamless;
mod timing;
mod verify;
pub use chip::{Chip, Isocell, Limits};
pub use control::Orientation;
pub use defect::{Defect, Defects, Retries};
pub use exposure::{Applied, Exposure, Integration};
pub use gain::{Codes, Gain};
pub use output::Imx858Output;
pub use owner::{Sensor, Setup, Timeouts};
pub use plan::{Controls, Program};
pub use timing::{Mode, ResetTiming};

const fn byte(address: u32) -> Register {
    Register::new(address, Width::U8)
}
const fn word(address: u32) -> Register {
    Register::new(address, Width::U16)
}

#[cfg(kani)]
mod proofs;
