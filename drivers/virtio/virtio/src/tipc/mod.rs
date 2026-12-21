//! Trusty IPC over a secure resource table and split virtqueues.
//!
//! [`Controller`] owns the resource table and firmware start/stop calls.
//! One device owns each pair of rings and a fixed set of pre-shared
//! message pages. The host serializes calls over [`trusty::Trusty`].
//! A pending notification must complete on that same conduit.
//!
//! linux: trusty-virtio.c and trusty-ipc.c. For this transport both ring
//! addresses and the addresses inside descriptors are opaque memory IDs.
mod ctrl;
mod device;
#[cfg(kani)]
mod proofs;
mod queue;
mod session;
pub mod table;
use crate::error::{Error, Fault};
pub use ctrl::{Config, Controller, State, Timeouts};
pub use device::{Channel, Device, Message, Status};
use hw::error::BusError;
pub use queue::Buffers;
pub use session::Session;
use trusty_ipc as wire;
fn bus(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::TrustyMonitor(k)),
    }
}
