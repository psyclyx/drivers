//! Capture setup and ownership failures.
hw::errors! {
    /// Bounded control waits.
    pub enum Wait{
        /// Top IRQ reset-done latch.
        Reset=>"TFE global reset",
        /// All requested composite groups retired.
        Frame=>"TFE frame",
    }
    /// Invalid configuration or operation.
    pub enum Invalid{
        /// Inappropriate controller state.
        State=>"invalid TFE state",
        /// Invalid path combination.
        Paths=>"invalid TFE input paths",
        /// Unavailable port or write-master conflict.
        Port=>"invalid TFE port",
        /// Invalid timing or input fields.
        Timing=>"invalid TFE timing",
        /// Dimensions, packing or stride disagree.
        Geometry=>"invalid TFE image geometry",
        /// Out-of-bounds mapping, alignment or size.
        Buffer=>"invalid TFE buffer",
        /// Missing protected output, incompatible arenas or forbidden CPU access.
        Protection=>"invalid TFE protected capture",
        /// Two to eight frame leases supported.
        Slots=>"invalid TFE frame slot count",
        /// Frame-drop and completion masks disagree.
        Sampling=>"invalid TFE sampling schedule",
        /// Complementary TFE selectors or stripe descriptions disagree.
        Pair=>"invalid TFE pair",
        /// No free software slot or double-buffered bank.
        Full=>"TFE queue full",
        /// Unknown or stale frame token.
        Frame=>"invalid TFE frame",
        /// Device still owns part of the requested frame.
        Busy=>"TFE frame pending",
        /// Sequence number exhausted.
        Exhausted=>"TFE frame sequence exhausted",
        /// Not an image processing control register.
        Tuning(u32)=>"invalid TFE tuning offset {:#x}",
        /// Invalid CDM target or insufficient output space.
        Commands=>"invalid TFE dispatcher request",
    }
    /// Hardware restrictions.
    pub enum Unsupported{
        /// Revision check failed.
        Version(u32)=>"unsupported TFE revision {:#x}",
        /// Port and format combination has no supported packer.
        Format=>"unsupported TFE pixel format",
        /// Dual operation is limited to synchronized pixel paths.
        Sync=>"unsupported TFE synchronization mode",
    }
    /// Hardware faults. The controller retains DMA ownership until reset.
    pub enum Fault{
        /// IRQ status indicates an error.
        Interrupt{top:u32,detail:u32,bus:u32}=>"TFE top {top:#x} detail {detail:#x} bus {bus:#x}",
        /// Consumed DMA address outside published slots.
        Address{wm:u8,addr:u32}=>"unexpected TFE client {wm} address {addr:#x}",
        /// Synchronized peers reported different consumed frame slots.
        Skew{wm:u8,left:u32,right:u32}=>"TFE client {wm} left {left:#x} right {right:#x}",
        /// The paired frontend was removed or failed.
        Peer=>"TFE peer failure",
        /// Configuration field failed to latch.
        Readback(usize)=>"TFE readback failure at {:#x}",
    }
}
