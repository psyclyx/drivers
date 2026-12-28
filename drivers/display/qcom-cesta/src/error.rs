//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// The new votes of a client to be granted.
        Grant(u8) => "the votes of client {} to be granted",
        /// The power domain to collapse.
        Collapse => "the display to power down",
    }
    /// Request errors.
    pub enum Invalid {
        /// Not started, or no frame to complete.
        State => "wrong state",
        /// Client 0 belongs to firmware, and there are eight more.
        Client(u8) => "client {} is not available",
        /// A frame or a vote of this client is still under way.
        Busy(u8) => "client {} is busy",
        /// The client runs in another mode.
        Mode => "client runs in another mode",
        /// Together the clients need more than the highest clock rate.
        Rate => "display clock demand too high",
        /// Together the clients need more than the memory gives.
        Bandwidth => "bandwidth demand too high",
    }
    /// Missing capabilities.
    pub enum Unsupported {
        /// Older versions take votes for the supply as well.
        Version(u32) => "voter version {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// The resource manager or the interconnect refused a vote.
        Vote(hw::Kind) => "vote {:?}",
    }
}
pub(crate) fn fault(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Vote(k)),
    }
}
