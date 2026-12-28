//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// CTL software reset.
        Reset => "CTL software reset",
        /// Frame completion.
        Frame => "Frame completion",
        /// A vote client to take its word.
        Votes => "vote client",
        /// VBIF client halt.
        Halt => "VBIF client halt",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid service configuration.
        Config => "Invalid service configuration",
        /// Wrong controller state.
        State => "Wrong controller state",
        /// Transaction outstanding.
        Busy => "Transaction outstanding",
        /// Display timing exceeds hardware fields.
        Timing => "Display timing exceeds hardware fields",
        /// Invalid DSC geometry.
        Compression => "Invalid DSC geometry",
        /// Invalid display layer.
        Layer(scanout::Invalid) => "Invalid display layer {:?}",
        /// Inconsistent DMA storage.
        Mapping => "Inconsistent DMA storage",
        /// Invalid mixer stage or blend.
        Blend => "Invalid mixer stage or blend",
        /// Invalid tear-check configuration.
        Tear => "Invalid tear-check configuration",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported SDE revision.
        Revision(u32) => "Unsupported SDE revision {:#x}",
        /// Unavailable storage modifier.
        Layout => "Unavailable storage modifier",
        /// Unsupported pixel format.
        Format => "Unsupported pixel format",
        /// Source pipe is not owned or lacks the requested capability.
        Pipe => "Source pipe lacks requested capability",
        /// Unsupported link configuration.
        Mode => "Unsupported link configuration",
    }
    /// Device faults.
    pub enum Fault {
        /// A commanded tear or auto-refresh gate did not latch.
        Trigger => "Display tear or auto-refresh gate ignored",
        /// An owned interrupt enable or mask did not latch.
        InterruptMask => "Display interrupt mask ignored",
        /// Interface underrun.
        Underrun => "Interface underrun",
        /// VBIF error, one bit per client.
        Bus(u32) => "VBIF error {:#x}",
        /// UBWC decoder fault.
        Compression(u32) => "UBWC fault {:#x}",
    }
}
