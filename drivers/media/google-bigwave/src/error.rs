//! Driver and hardware failure vocabulary.

hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait{
        /// Shared interrupt for the running job.
        Frame=>"Bigwave frame",
        /// Enable and outstanding transactions clear.
        Idle=>"Bigwave AXI idle",
    }
    /// Invalid integration, resource or job request.
    pub enum Invalid{
        /// Operation conflicts with the lifecycle state.
        State=>"Bigwave state",
        /// Busy session or engine.
        Busy=>"Bigwave busy",
        /// Invalid hardware or timeout configuration.
        Config=>"Bigwave configuration",
        /// Insufficient or invalid software table capacity.
        Capacity=>"Bigwave table capacity",
        /// Session handle is stale.
        Session=>"Bigwave session",
        /// Job handle is stale.
        Token=>"Bigwave job",
        /// A newer job or workload superseded the dispatch.
        Dispatch=>"Bigwave stale dispatch",
        /// Identifier space exhausted.
        Exhausted=>"Bigwave generation exhausted",
        /// Invalid dimensions or frame rate.
        Geometry=>"Bigwave geometry",
        /// Invalid, misaligned or stale DMA mapping.
        Buffer=>"Bigwave buffer",
        /// DMA mappings intersect.
        Alias=>"Bigwave DMA overlap",
        /// A buffer does not allow the requested device access.
        Access=>"Bigwave DMA access",
        /// Missing, duplicate or unexpected pointer binding.
        Binding(u16)=>"Bigwave binding for dword {}",
        /// Invalid profile rule at this dword index.
        Profile(u16)=>"Bigwave register rule {}",
        /// Caller and mapped image sizes disagree.
        Length=>"Bigwave image size",
        /// Nonzero read-only word or value outside a rule mask.
        Value(u16)=>"Bigwave register dword {}",
        /// Unordered or incomplete performance table.
        Table=>"Bigwave performance table",
        /// Cache partition outside caller grant.
        Partition=>"Bigwave physical partition",
        /// Unresolved power or bandwidth update.
        Vote=>"Bigwave vote pending",
    }
    /// Mismatched engine.
    pub enum Unsupported{
        /// Unexpected product ID.
        Product(u32)=>"Bigwave product {:#x}",
        /// Missing capabilities.
        Capability(u32)=>"Bigwave capability {:#x}",
        /// Request uses fields absent in this IP generation.
        Revision=>"Bigwave revision",
    }
    /// Hardware errors.
    pub enum Fault{
        /// Monitor denied the media request or its acknowledgement was lost.
        Protection(smccc::exynos::media::Error)=>"Bigwave protection {:?}",
        /// Engine fault interrupt or missing frame ready source.
        Status(u32)=>"Bigwave frame status {:#x}",
        /// Status readback did not accept the control bits.
        Control(u32)=>"Bigwave control {:#x}",
        /// Unexpected concurrent use of the engine.
        Active(u32)=>"Bigwave active {:#x}",
        /// Product or configuration changed during a command.
        Identity=>"Bigwave identity changed",
        /// External partition mapping failure.
        Route(gs_ssmt::Error)=>"Bigwave cache route {:?}",
        /// Performance provider rejected a vote.
        Power(hw::Kind)=>"Bigwave vote {:?}",
    }
}
