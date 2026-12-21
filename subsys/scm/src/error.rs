//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Explicit pre-acceptance rejection by a trusted service.
        Busy => "Secure service busy",
    }
    /// Request errors.
    pub enum Invalid {
        /// Positive retry deadline with an empty pacing interval.
        Timing => "Invalid secure service busy bound",
        /// Too many arguments.
        Args => "Too many arguments",
        /// Invalid or overlapping memory regions.
        Region => "Invalid or overlapping memory regions",
        /// Empty VM set, duplicate VM or invalid permissions.
        Owners => "Empty VM set, duplicate VM or invalid permissions",
        /// Assignment list exceeds ABI limits.
        Size => "Assignment list exceeds ABI limits",
        /// Invalid stream list for secure display control.
        Streams => "Invalid secure display stream list",
        /// A stream transition conflicts with the device or current phase.
        Transition => "Invalid secure display transition",
        /// Insufficient, unaligned or overlapping assignment buffer.
        Scratch => "Insufficient, unaligned or overlapping assignment buffer",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware rejected command.
        Service(u64) => "firmware status {:#x}",
        /// Context-bank attach or detach failed.
        Context(hw::Kind) => "context bank {:?}",
        /// Conduit failure.
        Transport(hw::Kind) => "transport {:?}",
    }
}
