//! Front end error vocabulary. The write side never waits: the decoder in
//! front resets it.
hw::errors! {
    /// Invalid configuration or operation.
    pub enum Invalid{
        /// Outside two to eight frame slots.
        Slots(u8)=>"invalid front end slot count {}",
        /// No output, or one that is not configured.
        Ports(u32)=>"invalid front end output set {:#x}",
        /// The variant lacks this output.
        Port(u8)=>"front end lacks output {}",
        /// Zero, or more than a size field holds.
        Size=>"invalid front end image size",
        /// Hardware context above two.
        Context(u8)=>"invalid front end context {}",
        /// Buffer short, not aligned to 256 bytes or past 40 address bits.
        Buffer=>"unusable front end buffer",
        /// Every slot is leased, or an output already has two frames.
        Full=>"front end queue full",
        /// The frame belongs to another controller or is released.
        Frame=>"stale front end frame",
        /// The hardware still owns this plane.
        Busy=>"front end frame still in flight",
        /// Command buffer too small, or register base past 24 bits.
        Commands=>"front end command list does not fit",
        /// Invalid state for this operation.
        State=>"invalid front end state",
    }
    /// Hardware restrictions.
    pub enum Unsupported{
        /// Hardware ID differs from an explicit expected ID.
        Version(u32)=>"unsupported front end hardware version {:#x}",
        /// This write master has no such packer.
        Samples(u8)=>"front end output {} cannot write this sample format",
    }
    /// Device-reported faults.
    pub enum Fault{
        /// A write master finished an address nobody queued.
        Address{wm:u8,addr:u32}=>"write master {wm} finished unknown address {addr:#x}",
    }
}
