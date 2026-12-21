//! Controller errors and wait labels.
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
