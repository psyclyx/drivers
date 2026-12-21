//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// DECON software reset.
        Reset => "DECON software reset",
        /// DECON run status.
        Run => "DECON run status",
        /// Idle at frame boundary.
        Idle => "Idle at frame boundary",
        /// Shadow update.
        Shadow => "Shadow update",
        /// Frame interrupt.
        Frame => "Frame interrupt",
        /// Per-frame stop.
        Drain => "Per-frame stop",
        /// Immediate stop.
        Halt => "Immediate stop",
        /// Color gamut DMA.
        Cgc => "Color gamut DMA",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid clocks or limits.
        Config => "Invalid clocks or limits",
        /// Wrong controller state.
        State => "Wrong controller state",
        /// An update is outstanding.
        Pending => "An update is outstanding",
        /// Invalid display geometry or timing.
        Timing => "Invalid display geometry or timing",
        /// Invalid DSC configuration.
        Compression => "Invalid DSC configuration",
        /// Invalid partial refresh area.
        Region => "Invalid partial refresh area",
        /// Window ownership or geometry error.
        Window => "Window ownership or geometry error",
        /// Invalid or duplicate display channel.
        Channel => "Invalid or duplicate display channel",
        /// Invalid color pipeline configuration.
        Color => "Invalid color pipeline configuration",
        /// Invalid gamut mapping.
        Mapping(scanout::Invalid) => "Invalid gamut mapping {:?}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Output unavailable on this controller.
        Route => "Output unavailable on this controller",
        /// Unsupported pixel mode.
        Mode => "Unsupported pixel mode",
        /// Unavailable color pipeline feature.
        Feature => "Unavailable color pipeline feature",
    }
    /// Device faults.
    pub enum Fault {
        /// The hardware TE source or gate did not latch.
        Trigger => "Display trigger ignored",
        /// An owned interrupt enable or mask did not latch.
        InterruptMask => "Display interrupt mask ignored",
        /// Display resource conflict.
        Conflict => "Display resource conflict",
        /// Hardware transfer timeout.
        Timeout => "Hardware transfer timeout",
        /// Failure reaching the secure display service.
Transport(hw::Kind) => "Secure monitor transport {:?}",
/// Rejected secure register write.
Secure(u32) => "Secure display service status {:#x}",
/// Gamut DMA failure.
        Cgc(u32) => "Gamut DMA failure {:#x}",
    }
}
