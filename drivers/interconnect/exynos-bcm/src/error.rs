//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid monitor layout or sampling interval.
        Config => "Invalid monitor layout or sampling interval",
        /// Monitor is in the wrong state.
        State => "Monitor is in the wrong state",
        /// Invalid physical sample buffer.
        Buffer => "Invalid physical sample buffer",
        /// Invalid event or filter field.
        Field => "Invalid event or filter field",
        /// Monitor or power domain index out of range.
        Index => "Monitor or power domain index out of range",
        /// Invalid or unassigned counter.
        Counter => "Invalid or unassigned counter",
        /// No compatible counter available.
        Full => "No compatible counter available",
        /// Sample index out of bounds.
        Sample => "Sample index out of bounds",
    }
    /// Device faults.
    pub enum Fault {
        /// DBGC service status.
        Service(u8) => "BCM status {}",
        /// Malformed monitor reply.
        Reply => "Malformed monitor reply",
        /// Invalid firmware sample.
        Row => "Invalid firmware sample",
        /// Firmware mailbox failure.
        Bus(hw::Kind) => "BCM transport {:?}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
