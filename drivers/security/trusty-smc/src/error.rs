//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Trusty service continuation.
        Service => "Trusty service continuation",
        /// Trusty CPU idle.
        Idle => "Trusty CPU idle",
    }
    /// Request errors.
    pub enum Invalid {
        /// Monitor unavailable in this state.
        State => "Monitor unavailable in this state",
        /// A different service is pending.
        Retry => "A different service is pending",
        /// Invalid wait bound.
        Time => "Invalid wait bound",
        /// Receive and transmit mailboxes must be distinct complete pages.
        Mailbox => "Receive and transmit mailboxes must be distinct complete pages",
        /// Memory region alignment, page count, range or alias.
        Region => "Memory region alignment, page count, range or alias",
        /// Invalid legacy memory index.
        Attributes => "Invalid legacy memory index",
        /// No free memory object.
        Capacity => "No free memory object",
        /// Unrecognized memory object.
        Handle => "Unrecognized memory object",
        /// Insufficient service memory.
        Buffer => "Insufficient service memory",
        /// Invalid CPU index.
        Cpu => "Invalid CPU index",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported Trusty API.
        Api(u32) => "Trusty API {}",
        /// Unsupported FF-A API.
        Ffa(u32) => "FF-A API {:#x}",
        /// Legacy API needs a single shared physical region.
        Memory => "Legacy API needs a single shared physical region",
        /// Unsupported log API.
        Log(i32) => "log API {}",
        /// Concurrent NOP requires SMP firmware.
        Nop => "Concurrent NOP requires SMP firmware",
    }
    /// Device faults.
    pub enum Fault {
        /// Monitor conduit failure.
        Bus(hw::Kind) => "monitor {:?}",
        /// Unexpected monitor reply.
        Protocol => "Unexpected monitor reply",
        /// Service failure.
        Service(i32) => "service {}",
        /// FF-A error.
        Ffa(i32) => "FF-A {}",
        /// Trusty panicked.
        Crashed => "Trusty panicked",
        /// Continuation budget exhausted.
        Interrupted => "Continuation budget exhausted",
        /// Memory ownership uncertain, reset the endpoint.
        Ownership => "Memory ownership uncertain, reset the endpoint",
        /// Log overwritten while reading.
        Overrun => "Log overwritten while reading",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
