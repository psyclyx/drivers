//! Decoder error vocabulary.
hw::errors! {
    /// Wait sites.
    pub enum Wait{
        /// Global hardware state reset.
        Logic=>"CSID logic reset",
        /// Software register reset.
        Registers=>"CSID register reset",
        /// Reset one path.
        Path(u8)=>"CSID path {} reset",
        /// Quiesce one path.
        Halt(u8)=>"CSID path {} halt",
        /// Stable split timestamp.
        Timestamp(u8)=>"CSID path {} timestamp",
    }
    /// Invalid configuration or operation.
    pub enum Invalid{
        /// Source must be a zero-based instance 0 through 3.
        Phy(u8)=>"invalid CSID PHY index {}",
        /// Empty bitmap, unconfigured or inactive path requested.
        Paths(u8)=>"invalid CSID path set {:#x}",
        /// Pixel route in an RDI slot, or the reverse.
        Route(u8)=>"invalid CSID route on path {}",
        /// Empty or nonrepresentable inclusive crop.
        Crop=>"invalid CSID crop",
        /// Paired capture requires an otherwise unrouted receiver.
        Pair=>"invalid CSID pair",
        /// A capture filter cannot be represented.
        Capture=>"invalid CSID capture filter",
        /// Unsupported interrupt selection.
        Events(u32)=>"invalid CSID event mask {:#x}",
        /// A timed poll needs a nonzero interval.
        Interval=>"invalid CSID polling interval",
        /// Invalid state for this operation.
        State=>"invalid CSID state",
    }
    /// Hardware restrictions.
    pub enum Unsupported{
        /// Hardware ID differs from an explicit expected ID.
        Version(u32)=>"unsupported CSID hardware version {:#x}",
        /// Fused-off pixel pipe.
        Pixel=>"CSID has no pixel pipe",
        /// CSI-2 v1.1 supports only four channels.
        Channel(u8)=>"unsupported CSID virtual channel {}",
        /// Decoder cannot forward this data type in the requested form.
        Format(u8)=>"unsupported CSID data type {:#x}",
    }
    /// Device-reported faults.
    pub enum Fault{
        /// A readable configuration word did not latch.
        Readback{offset:usize,observed:u32}=>"CSID register {offset:#x} returned {observed:#x}",
        /// An IPP stripe failed, so the combined frame is unusable.
        Stripe{left:u32,right:u32}=>"CSID IPP left {left:#x} right {right:#x}",
        /// Receiver FIFO overflow or excessive synchronization errors.
        Receiver(u32)=>"fatal CSID receiver status {:#x}",
    }
}
