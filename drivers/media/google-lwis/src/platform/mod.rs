//! Device resources common to register, I²C, SPI and cache clients.
//! Run these paths on a worker, serialized with device lifecycle.
pub mod clocks;
pub mod dpm;
pub mod power;
pub mod slc;

use crate::{Error, Fault};
use hw::{Kind, error::BusError};

fn failure(e: impl BusError, make: impl FnOnce(Kind) -> Fault) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => make(kind).into(),
    }
}
