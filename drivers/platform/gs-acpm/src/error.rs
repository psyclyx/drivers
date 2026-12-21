//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Queue space.
        Space => "Queue space",
        /// Firmware response.
        Response => "Firmware response",
        /// Requests drained.
        Drain => "Requests drained",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid SRAM window or timeout.
        Config => "Invalid SRAM window or timeout",
        /// Not running.
        State => "Not running",
        /// Unknown channel.
        Channel => "Unknown channel",
        /// Wrong command or buffer size.
        Size => "Wrong command or buffer size",
        /// Channel has outstanding requests.
        Busy => "Channel has outstanding requests",
        /// Invalid buffer name.
        Name => "Invalid buffer name",
        /// Reserved sequence bits are set.
        Tag => "Reserved sequence bits are set",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported channel type.
        Type(u32) => "Unsupported channel type {}",
        /// Receive-only buffer.
        ReceiveOnly => "Receive-only buffer",
    }
    /// Device faults.
    pub enum Fault {
        /// ACPM changed the export during every pair of reads.
        Unstable => "Unstable firmware data",
        /// Invalid framework or channel directory.
        Directory => "Invalid framework or channel directory",
        /// Invalid SRAM range.
        Region => "Invalid SRAM range",
        /// Ring index outside queue.
        Cursor(u32) => "Invalid queue index {}",
        /// Doorbell access failed.
        Mailbox => "Doorbell access failed",
        /// Invalid plugin buffer chain.
        LinkedList => "Invalid plugin buffer chain",
        /// Unknown or stale response.
        Sequence(u8) => "Unexpected sequence {}",
    }
}
pub(crate) fn mailbox(e: gs_mailbox::Error) -> Error {
    match e {
        gs_mailbox::Error::Gone => Error::Gone,
        _ => Error::Device(Fault::Mailbox),
    }
}
