//! Controller errors and wait labels.
use hw::{
    Kind,
    error::{BusError, Vocabulary},
};
/// A client's own error for a failure of its endpoint. Removal stays
/// [`hw::Error::Gone`]. Any other kind goes into the client's fault.
#[inline]
pub fn translate<V: Vocabulary>(e: impl BusError, fault: fn(Kind) -> V::Fault) -> hw::Error<V> {
    match e.bus_kind() {
        Kind::Gone => hw::Error::Gone,
        k => hw::Error::Device(fault(k)),
    }
}
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// IPC transmit space.
        Space => "IPC transmit space",
        /// IPC incoming message.
        Message => "IPC incoming message",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint failure.
        Transport(hw::Kind) => "IPC transport {:?}",
        /// Invalid response length.
        Length => "Invalid response length",
    }
}
