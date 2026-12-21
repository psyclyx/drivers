//! Distinguish caller errors, unsupported modes and device faults.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Handoff from the previous owner.
        Idle=>"G2D handoff",
        /// Finish a global reset.
        Reset=>"G2D reset",
        /// Frame progress.
        Frame=>"G2D completion",
    }
    /// Invalid resources, lifecycle or image description.
    pub enum Invalid{
        /// Wrong lifecycle stage.
        State=>"G2D state",
        /// Invalid timing or throughput description.
        Config=>"G2D configuration",
        /// No available command slot or outstanding work during retuning.
        Busy=>"G2D busy",
        /// Invalid command memory extent or alignment.
        Commands=>"G2D command storage",
        /// DMA mapping, alignment, busy or stale ticket.
        Buffer(blit::Error)=>"G2D mapping {:?}",
        /// Unsupported width, height, pitch, crop or alignment.
        Geometry=>"G2D geometry",
        /// Invalid layer count, source order or shape.
        Layers=>"G2D composition",
        /// Invalid color curve or stage configuration.
        Hdr=>"G2D HDR fields",
        /// Incorrect frame rate, overcommitted or missing resource vote.
        Rate=>"G2D demand",
        /// Mismatched image protection or missing monitor.
        Protection=>"G2D image protection",
        /// Too many filter or transfer coefficients.
        Program=>"G2D list size",
    }
    /// Operations outside this hardware profile.
    pub enum Unsupported{
        /// Unexpected hardware identity.
        Revision(u32)=>"G2D revision {:#x}",
        /// Unsupported format, memory modifier or alpha interpretation.
        Format=>"G2D format",
        /// Unsupported compression mode.
        Compression=>"G2D compression",
        /// Unrepresentable or unsupported scaler ratio.
        Scale=>"G2D scale",
        /// Unknown HDR register layout.
        Hdr=>"G2D HDR layout",
    }
    /// Faults retaining ownership until reset or isolation.
    pub enum Fault{
        /// Transfer error or unexpected direct-mode completion.
        Status(u32)=>"G2D status {:#x}",
        /// Slot state disagrees with the active job set.
        Sequence(u32)=>"G2D job state {:#x}",
        /// Reset state or identity changed unexpectedly.
        Reset=>"G2D reset detected",
        /// Failed monitor transaction. Keep affected mappings pinned
        /// until a successful reset or independent isolation and release.
        Protection(smccc::exynos::media::Error)=>"G2D protection service {:?}",
        /// External resource provider failed.
        Vote(hw::Kind)=>"G2D resource vote {:?}",
    }
}
