//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Remote FIFO publication.
        Fifo => "Remote FIFO publication",
        /// Two-way GLINK channel open.
        Open => "Two-way GLINK channel open",
        /// Channel close.
        Close => "Channel close",
        /// Fragment transmission.
        Send => "Fragment transmission",
    }
    /// Request errors.
    pub enum Invalid {
        /// Inactive GLINK edge or channel.
        State => "Inactive GLINK edge or channel",
        /// Invalid channel resources or wait configuration.
        Config => "Invalid channel resources or wait configuration",
        /// Wrong FIFO mapping.
        Memory => "Wrong FIFO mapping",
        /// Empty, embedded NUL, overlong or duplicate name.
        Name => "Empty, embedded NUL, overlong or duplicate name",
        /// Invalid channel index.
        Channel => "Invalid channel index",
        /// Message or buffer length.
        Length => "Message or buffer length",
        /// In-flight data or open channels.
        Busy => "In-flight data or open channels",
        /// Invalid receive or remote intent capacity.
        Slots => "Invalid receive or remote intent capacity",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported GLINK version.
        Version(u16) => "GLINK version {}",
        /// Unknown native command.
        Command(u16) => "GLINK command {}",
        /// Wrong transport mode.
        Mode => "Wrong transport mode",
    }
    /// Device faults.
    pub enum Fault {
        /// Shared-memory service failure.
        Smem(hw::Kind) => "SMEM error {:?}",
        /// Malformed message RAM table or shared FIFO layout.
        Geometry => "Malformed message RAM table or shared FIFO layout",
        /// Invalid FIFO head or tail.
        Cursor => "Invalid FIFO head or tail",
        /// Invalid command fields or length.
        Frame => "Invalid command fields or length",
        /// Unexpected or duplicate channel ID.
        Channel => "Unexpected or duplicate channel ID",
        /// Invalid, stale or duplicate receive intent.
        Intent => "Invalid, stale or duplicate receive intent",
        /// Remote intent table full.
        Capacity => "Remote intent table full",
        /// Peer declined an intent request.
        Denied => "Peer declined an intent request",
        /// Inconsistent fragment length or sequence.
        Fragment => "Inconsistent fragment length or sequence",
        /// Peer reset during operation.
        Reset => "Peer reset during operation",
        /// Peer closed the channel.
        Closed => "Peer closed the channel",
    }
}
pub(crate) fn smem(e: qcom_smem::Error) -> Error {
    match e {
        qcom_smem::Error::Gone => Error::Gone,
        _ => Error::Device(Fault::Smem(e.kind())),
    }
}
