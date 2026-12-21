//! Submission, hardware and lifecycle failures.

hw::errors! {
    /// Bounded transfer waits.
    pub enum Wait{
        /// Compression or decompression.
        Frame=>"SMFC frame",
        /// Camera-driven encode.
        Camera=>"SMFC camera stream",
    }
    /// Invalid arguments or ownership.
    pub enum Invalid{
        /// Timed waits need a nonzero polling interval.
        Interval=>"invalid SMFC poll interval",
        /// Incompatible lifecycle stage.
        State=>"invalid SMFC state",
        /// A request or output still owns the DMA arenas.
        Busy=>"SMFC busy",
        /// Mismatched or stale request identity.
        Job=>"invalid SMFC job",
        /// Request identifier space exhausted.
        Exhausted=>"SMFC job counter exhausted",
        /// Invalid DMA address or byte count.
        Buffer=>"invalid SMFC DMA range",
        /// Frame, crop or plane geometry.
        Geometry=>"invalid SMFC geometry",
        /// Two buffers or image planes alias.
        Overlap=>"overlapping SMFC buffers",
        /// Compression quality or custom quantizers.
        Quantization=>"invalid SMFC quantization",
        /// Compression restart interval.
        Restart=>"invalid SMFC restart interval",
        /// Frame dimensions disagree with the requested output.
        Size=>"SMFC decoded size mismatch",
        /// Invalid or truncated baseline stream.
        Jpeg(jpeg::Error)=>"SMFC JPEG input {:?}",
        /// Camera input must be prepared before dispatch.
        Camera=>"invalid SMFC camera ownership",
        /// Required safe output capacity.
        Capacity(u64)=>"SMFC output requires {} bytes",
    }
    /// Unsupported hardware or transfer.
    pub enum Unsupported{
        /// Encode-only hardware.
        Decode=>"SMFC decode unavailable",
        /// No secondary codec.
        Thumbnail=>"SMFC secondary codec unavailable",
        /// Unsupported camera mode or input packing.
        Camera=>"SMFC camera mode unavailable",
        /// Incompatible raw and coded subsampling.
        Sampling=>"unsupported SMFC sampling",
        /// Decoder table selectors or component labels.
        Selectors=>"unsupported SMFC component selectors",
    }
    /// Engine failures.
    pub enum Fault{
        /// Software reset failed to latch or release.
        Reset(u32)=>"SMFC reset control {:#x}",
        /// Unexpected primary status.
        Main(u32)=>"SMFC main status {:#x}",
        /// Secondary fault or missing secondary completion.
        Secondary(u32)=>"SMFC secondary status {:#x}",
        /// The encoder reported an impossible length.
        Size(u32)=>"SMFC output size {}",
    }
}
