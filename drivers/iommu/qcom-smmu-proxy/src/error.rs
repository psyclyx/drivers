//! Errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Room in the message queue.
        Send => "Room in the queue to the trusted VM",
        /// Answer of the trusted machine.
        Response => "Trusted VM response",
    }
    /// Request errors.
    pub enum Invalid {
        /// One to four machines can get access.
        Access => "Number of machines with access",
        /// The response to an earlier request is still to come. Call
        /// [`crate::Proxy::settle`] first.
        Owed => "Earlier response still to come",
    }
    /// Device faults.
    pub enum Fault {
        /// Queue failure.
        Transport(hw::Kind) => "Queue to the trusted VM {:?}",
        /// The trusted machine refused, with a Linux error code.
        Refused(i32) => "Trusted VM returned {}",
        /// Response of the wrong length, or an empty mapping.
        Wire => "Malformed trusted VM response",
    }
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
