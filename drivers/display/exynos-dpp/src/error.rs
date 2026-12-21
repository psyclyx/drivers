//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// DMA software reset.
        DmaReset => "DMA software reset",
        /// DPP software reset.
        CoreReset => "DPP software reset",
        /// DMA frame completion.
        Frame => "DMA frame completion",
        /// DMA idle.
        Idle => "DMA idle",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid channel, mapping or timing.
        Config => "Invalid channel, mapping or timing",
        /// Channel is in the wrong state.
        State => "Channel is in the wrong state",
        /// Invalid display plane.
        Layer(scanout::Invalid) => "Invalid display plane {:?}",
        /// Image dimensions exceed channel limits.
        Size => "Image dimensions exceed channel limits",
        /// Invalid occluded rectangle.
        Block => "Invalid occluded rectangle",
        /// Invalid compressed layout or alignment.
        Layout => "Invalid compressed layout or alignment",
        /// Invalid HDR coefficient or curve point.
        Hdr => "Invalid HDR coefficient or curve point",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Pixel format unavailable on this channel.
        Format => "Pixel format unavailable on this channel",
        /// Unsupported rotation, reflection or scaling.
        Transform => "Unsupported rotation, reflection or scaling",
        /// Compression unavailable on this channel.
        Compression => "Compression unavailable on this channel",
        /// This channel has no assigned secure ID.
Protection => "No secure display channel",
/// Channel has no HDR stage.
        Hdr => "Channel has no HDR stage",
    }
    /// Device faults.
    pub enum Fault {
        /// Failure reaching the secure display service.
Transport(hw::Kind) => "Secure monitor transport {:?}",
/// Rejected engine protection transition.
Protection(u32) => "Display protection service status {:#x}",
/// The DMA master security register disagrees with the firmware.
Security(u32) => "Unexpected master security {:#x}",
/// DMA channel fault.
        Dma(u32) => "DMA fault bits {:#x}",
        /// Core configuration error.
        Core(u32) => "DPP configuration error {:#x}",
    }
}
