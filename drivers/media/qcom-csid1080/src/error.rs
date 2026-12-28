//! Decoder error vocabulary.
hw::errors! {
    /// Wait sites.
    pub enum Wait{
        /// Registers and state back to reset values.
        Software=>"CSID register reset",
        /// All paths halted and reset.
        Paths=>"CSID path reset",
        /// A split timestamp that does not change under the reader.
        Timestamp(u8)=>"CSID path {} timestamp",
    }
    /// Invalid configuration or operation.
    pub enum Invalid{
        /// PHY or generator number out of range.
        Source(u8)=>"invalid CSID source {}",
        /// Empty set, or paths that are not configured.
        Paths(u16)=>"invalid CSID path set {:#x}",
        /// Two streams on one path, or a path this variant lacks.
        Path(u8)=>"invalid CSID path {}",
        /// Empty crop or one past the 14-bit start limit.
        Crop=>"invalid CSID crop",
        /// Extra data types not packed from slot one upwards.
        Types=>"invalid CSID extra data types",
        /// Invalid state for this operation.
        State=>"invalid CSID state",
    }
    /// Hardware restrictions.
    pub enum Unsupported{
        /// Hardware ID differs from an explicit expected ID.
        Version(u32)=>"unsupported CSID hardware version {:#x}",
        /// The channel field has five bits.
        Channel(u8)=>"unsupported CSID virtual channel {}",
        /// No decode format for this sample depth.
        Format(u8)=>"unsupported CSID sample depth {}",
        /// Crop, output format and epoch of a pixel path come from the
        /// command buffer of the image pipeline.
        Pixel(u8)=>"CSID pixel path {} takes this setting from a command buffer",
    }
    /// Device-reported faults.
    pub enum Fault{
        /// Lane overflow, header or stream errors, or too many CRC errors.
        Receiver(u32)=>"fatal CSID receiver status {:#x}",
    }
}
