//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// DBGC outgoing slot.
        Space => "DBGC outgoing slot",
        /// DBGC reply.
        Reply => "DBGC reply",
        /// DBGC one-way delivery.
        Consumed => "DBGC one-way delivery",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid channel geometry or timing.
        Config => "Invalid channel geometry or timing",
        /// Unexpected controller state.
        State => "Unexpected controller state",
        /// Invalid plugin.
        Plugin => "Invalid plugin",
        /// Stale channel or unassigned endpoint.
        Channel => "Stale channel or unassigned endpoint",
        /// Incorrect message length or flags.
        Message => "Incorrect message length or flags",
        /// Unknown CPU or unavailable membership.
        Cpu => "CPU outside monitor topology",
        /// A powered core must report a stable programmable PMU selector.
        Counter => "Invalid PMU selector",
        /// Another operation owns this slot.
        Busy => "Another operation owns this slot",
        /// Outdated completion token.
        Ticket => "Outdated completion token",
        /// Unread notification.
        Notice => "Unread notification",
    }
    /// Device faults.
    pub enum Fault {
        /// Performance monitor access failure.
        Counter(hw::Kind) => "PMU access failed {:?}",
        /// Firmware refused a monitor enable or disable transition.
        Enable => "Unexpected monitor enable state",
        /// Doorbell access failed.
        Mailbox => "Doorbell access failed",
        /// Invalid channel assignment.
        Assignment => "Invalid channel assignment",
        /// Malformed DBGC reply.
        Reply(u32) => "Malformed DBGC reply {:#x}",
        /// SJTAG status word with a nonzero command error.
        Sjtag(u32) => "SJTAG status {:#x}",
        /// DBGC command rejected.
        Rejected(u32) => "DBGC rejected command {:#x}",
        /// Duplicate or unrecognized incoming message.
        Event => "Duplicate or unrecognized incoming message",
        /// Debug controller did not restart.
        Reset => "Debug controller did not restart",
        /// Power control access failed.
        Bus(hw::Kind) => "Power control access failed {:?}",
    }
}
pub(crate) fn mailbox(e: gs_mailbox::Error) -> Error {
    match e {
        gs_mailbox::Error::Gone => Error::Gone,
        _ => Fault::Mailbox.into(),
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
