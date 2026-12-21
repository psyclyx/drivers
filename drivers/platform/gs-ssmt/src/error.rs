//! SSMT request and programming diagnostics.
hw::errors! {
    /// Invalid changes to a table.
    pub enum Invalid{
        /// Invalid lifecycle state.
        State=>"SSMT state",
        /// Empty or inaccessible stream selection.
        Streams=>"SSMT stream mask",
        /// Table size or enabled ID mask is invalid.
        Config=>"SSMT configuration",
        /// A rule supplied no attributes.
        Empty=>"empty SSMT rule",
        /// Two rules target the same field of the same stream.
        Overlap=>"overlapping SSMT fields",
        /// Virtual ID outside the caller's domains.
        Vid(u8)=>"SSMT virtual ID {}",
        /// Partition ID outside the caller's ownership.
        Pid(u8)=>"SSMT partition ID {}",
        /// Invalid cache or allocation field.
        Attribute(u8)=>"SSMT cache attribute {:#x}",
    }
    /// Unavailable register bank or operating mode.
    pub enum Unsupported{
        /// The MMIO window lacks a selected attribute.
        Aperture=>"SSMT aperture",
        /// Mode field is reserved.
        Mode(u32)=>"SSMT mode {:#x}",
        /// The requested pass-through or context operation does not apply.
        Policy=>"unsupported SSMT policy",
    }
    /// Hardware failures.
    pub enum Fault{
        /// Verification failed at the indicated byte offset.
        Write(usize)=>"SSMT write rejected at {:#x}",
        /// Stream selection changed while the client held a mapping.
        Changed=>"SSMT index mode changed",
    }
}
