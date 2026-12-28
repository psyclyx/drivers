//! Controller errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// The controller is not in a state that allows the request.
        State => "controller not ready",
        /// Client slot out of range or not bound.
        Slot(usize) => "client slot {}",
        /// A slot that still holds a vote cannot be bound again.
        Busy(usize) => "client slot {} still votes",
        /// Unknown node number.
        Node(u16) => "unknown node {}",
        /// No links lead from one end to the other.
        Route => "no route between the nodes",
        /// The path belongs to another voter.
        Voter => "path belongs to another voter",
        /// More than 2^32 - 1 kB/s.
        Rate => "bandwidth out of range",
    }
    /// Missing resources.
    pub enum Unsupported {
        /// A bus clock manager without an address or without factors.
        Absent(&'static str) => "{} is not in the command database",
        /// More managers in one clock domain than one request can hold.
        Domain(u8) => "clock domain {} does not fit a request",
    }
    /// Device faults.
    pub enum Fault {
        /// Vote failed.
        Vote(hw::Kind) => "bandwidth vote {:?}",
        /// A QoS register did not take its value.
        Readback(usize) => "QoS readback at {:#x}",
    }
}
pub(crate) fn fault(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Vote(k)),
    }
}
