//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// GSA mailbox response.
        Response => "GSA mailbox response",
    }
    /// Request errors.
    pub enum Invalid {
        /// Unexpected GSA command or wake state.
        State => "Unexpected GSA command or wake state",
        /// Invalid DMA mapping or buffer size.
        Buffer => "Invalid DMA mapping or buffer size",
        /// Invalid request length.
        Length => "Invalid request length",
        /// GSC command and data direction disagree.
        Direction => "GSC command and data direction disagree",
        /// Mailbox already in use.
        Busy => "Mailbox already in use",
    }
    /// Device faults.
    pub enum Fault {
        /// Malformed or stale response.
        Reply => "Malformed or stale response",
        /// Command rejected by firmware.
        Remote(u32) => "GSA error {}",
        /// SJTAG status word with a nonzero error field.
        Sjtag(u32) => "SJTAG status {:#x}",
        /// Invalid mailbox geometry.
        Mailbox => "Invalid mailbox geometry",
    }
}
pub(crate) fn mailbox(e: gs_mailbox::Error) -> Error {
    match e {
        gs_mailbox::Error::Gone => Error::Gone,
        gs_mailbox::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: Wait::Response,
            timeout,
        },
        _ => Error::Device(Fault::Mailbox),
    }
}
