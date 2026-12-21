//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// CTL software reset.
        Reset => "CTL software reset",
        /// Frame completion.
        Frame => "Frame completion",
        /// Timing engine shutdown.
        Drain => "Timing engine shutdown",
        /// VBIF client halt.
        Halt => "VBIF client halt",
        /// MISR result.
        Crc => "MISR result",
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
        /// Crop, dimension or placement error.
        Geometry => "Crop, dimension or placement error",
        /// Invalid mixer stage or blend.
        Blend => "Invalid mixer stage or blend",
        /// Incompatible multirect inputs.
        Multirect => "Incompatible multirect inputs",
        /// Unrepresentable scale factor.
        Scaler => "Unrepresentable scale factor",
        /// Invalid tear-check configuration.
        Tear => "Invalid tear-check configuration",
        /// Color coefficient, table, dither or flag exceeds the DSPP field.
        Color => "Invalid DSPP color profile",
        /// Protected mappings or stream state conflict with the frame.
        Protection => "Invalid protected display configuration",
        /// Invalid mask layout.
        Corner => "Invalid mask layout",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported SDE revision.
        Revision(u32) => "Unsupported SDE revision {:#x}",
        /// Unavailable storage modifier.
        Layout => "Unavailable storage modifier",
        /// Unsupported pixel format.
        Format => "Unsupported pixel format",
        /// Source pipe lacks requested capability.
        Pipe => "Source pipe lacks requested capability",
        /// Unsupported link configuration.
        Mode => "Unsupported link configuration",
    }
    /// Device faults.
    pub enum Fault {
        /// Window-relative mismatch during continuous video takeover.
        Handoff(u32) => "Unexpected SDE setup at offset {:#x}",
        /// A commanded tear or auto-refresh gate did not latch.
        Trigger => "Display tear or auto-refresh gate ignored",
        /// An owned interrupt enable or mask did not latch.
        InterruptMask => "Display interrupt mask ignored",
        /// Interface underrun.
        Underrun => "Interface underrun",
        /// VBIF error.
        Bus(u32) => "VBIF error {:#x}",
        /// UBWC decoder fault.
        Compression(u32) => "UBWC fault {:#x}",
        /// Secure context-bank or SD_CTRL operation failed.
        Security(scm::Error) => "Secure stream switch {:?}",
    }
}
impl From<dsi::handoff::Mismatch> for Fault {
    fn from(dsi::handoff::Mismatch(r): dsi::handoff::Mismatch) -> Self {
        Self::Handoff(r.offset as u32)
    }
}
