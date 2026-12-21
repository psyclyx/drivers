//! Driver error vocabulary.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Reset acknowledgement.
        Reset=>"LME software reset",
        /// Register-copy completion.
        Corex=>"LME COREX copy",
        /// Pipeline idle.
        Idle=>"LME pipeline idle",
        /// Final output frame.
        Frame=>"LME frame end",
    }
    /// Rejected operation.
    pub enum Invalid{
        /// Illegal lifecycle phase.
        State=>"LME state",
        /// Empty polling interval.
        Bound=>"LME polling interval",
        /// Input dimensions do not fit cache fields.
        Size=>"LME raster size",
        /// Cost or search configuration outside hardware bounds.
        Search=>"LME search parameters",
        /// DMA mapping or lease.
        Buffer(blit::Error)=>"LME image buffer {:?}",
        /// Invalid or stale interrupt snapshot.
        Event=>"LME event identity",
    }
    /// Incompatible silicon.
    pub enum Unsupported{
        /// Unexpected IP version.
        Version(u32)=>"LME version {:#x}",
    }
    /// Device or power service failure.
    pub enum Fault{
        /// Provider refused an absolute resource request.
        Resource(hw::Kind)=>"LME resources {:?}",
        /// Configuration readback did not match.
        Readback(usize)=>"LME register {:#x}",
        /// Hardware queue or processing engine unexpectedly active.
        Busy=>"LME hardware still active",
        /// Fatal IRQ causes.
        Interrupt(u16)=>"LME interrupt {:#x}",
        /// Wrong frame counter or active set.
        Identity(u32)=>"LME completion {:#x}",
        /// The image lease is absent at frame end.
        Ownership=>"LME lease mismatch",
    }
}
