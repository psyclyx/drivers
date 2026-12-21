//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Global compressor reset.
        Global => "Global compressor reset",
        /// Compression FIFO reset.
        Fifo => "Compression FIFO reset",
        /// Compression engine idle.
        Disable => "Compression engine idle",
        /// Compression completion.
        Compress => "Compression completion",
        /// Decompression completion.
        Decompress => "Decompression completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid engine state.
        State => "Invalid engine state",
        /// Invalid FIFO layout or cursors.
        Queue => "Invalid FIFO layout or cursors",
        /// Invalid DMA buffer.
        Buffer => "Invalid DMA buffer",
        /// Address outside a 40-bit DMA window.
        Address => "Address outside a 40-bit DMA window",
        /// Page must be 4096 bytes on a 4096-byte boundary.
        Page => "Page must be 4096 bytes on a 4096-byte boundary",
        /// Invalid compressed source.
        Source => "Invalid compressed source",
        /// Invalid or inactive command slot.
        Tag => "Invalid or inactive command slot",
        /// Requests remain active.
        Busy => "Requests remain active",
        /// Output buffer too short.
        Length => "Output buffer too short",
        /// Invalid polling interval.
        Timing => "Invalid polling interval",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported descriptor type.
        Descriptor(u8) => "Unsupported descriptor type {}",
        /// Insufficient decompression slots.
        Commands(u8) => "Only {} decompression slots",
        /// Result writeback unavailable.
        Result => "Result writeback unavailable",
        /// Platform reset required with active commands.
        Reset => "Platform reset required with active commands",
    }
    /// Device faults.
    pub enum Fault {
        /// Failed to initialize the FIFO.
        Enable => "Failed to initialize the FIFO",
        /// Invalid completion index.
        Index(u16) => "Invalid completion index {:#x}",
        /// Malformed compression descriptor.
        Descriptor => "Malformed compression descriptor",
        /// Decompressor error.
        Decompression(u8) => "Decompression status {:#x}",
        /// Fatal engine fault.
        Engine(u64) => "Engine error {:#x}",
    }
}
