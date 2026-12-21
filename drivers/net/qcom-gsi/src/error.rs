//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// GSI firmware enabled.
        Firmware => "GSI firmware enabled",
        /// Channel control completion.
        Channel => "Channel control completion",
        /// Event control completion.
        Event => "Event control completion",
        /// Generic execution environment command.
        Remote => "Generic execution environment command",
        /// Channel reset hold time.
        Settle => "Channel reset hold time",
        /// Channel stop retry.
        Stop => "Channel stop retry",
        /// Remote command retry.
        Retry => "Remote command retry",
        /// Transfer completion.
        Transfer => "Transfer completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation in wrong lifecycle state.
        State => "Operation in wrong lifecycle state",
        /// Resource or command in use.
        Busy => "Resource or command in use",
        /// Channel or event index outside aperture.
        Index => "Channel or event index outside aperture",
        /// Invalid channel configuration.
        Channel => "Invalid channel configuration",
        /// Ring size or alignment.
        Ring => "Ring size or alignment",
        /// Overlapping DMA ranges.
        Overlap => "Overlapping DMA ranges",
        /// Transfer metadata capacity.
        Slots => "Transfer metadata capacity",
        /// Insufficient ring credits.
        Credits => "Insufficient ring credits",
        /// Invalid payload, opcode or chain.
        Part => "Invalid payload, opcode or chain",
        /// Command does not match pending operation.
        Command => "Command does not match pending operation",
        /// Transfer unsuitable for channel.
        Protocol => "Transfer unsuitable for channel",
        /// Invalid peripheral address.
        Address => "Invalid peripheral address",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported channel or event count.
        Limits => "Unsupported channel or event count",
    }
    /// Device faults.
    pub enum Fault {
        /// Unexpected channel state.
        State(u8) => "unexpected channel state {:#x}",
        /// GSI firmware error log.
        Global(u32) => "firmware error log {:#x}",
        /// Bus or engine failure.
        General(u32) => "engine fault {:#x}",
        /// Remote command failure.
        Remote(u8) => "remote command returned {:#x}",
        /// Invalid device event producer pointer.
        Cursor(u32) => "event cursor {:#x}",
        /// Unknown completion code.
        Event(u8) => "bad completion {:#x}",
        /// Event does not match a live transaction.
        Mismatch => "Event does not match a live transaction",
        /// Completion exceeds receive capacity.
        Count => "Completion exceeds receive capacity",
        /// Retry limit exhausted.
        Busy => "Retry limit exhausted",
    }
}
