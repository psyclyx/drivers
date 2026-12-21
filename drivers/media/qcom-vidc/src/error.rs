//! Error vocabulary shared by register, HFI and session paths.
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait{
        /// Controller firmware boot.
        Boot=>"Venus controller boot",
        /// System message queue acknowledgement.
        Init=>"Venus system initialization",
        /// Queue completion or unsolicited event.
        Message=>"Venus response",
        /// Specific session response.
        Command=>"Venus session command",
        /// Firmware idle and ready to suspend.
        Collapse=>"Venus power collapse",
    }
    /// Caller, state or resource errors.
    pub enum Invalid{
        /// State disallows this operation.
        State=>"Venus lifecycle state",
        /// Controller or session is busy.
        Busy=>"Venus operation outstanding",
        /// Invalid session or stale handle.
        Session=>"Venus session",
        /// Control token is no longer outstanding.
        Token=>"Venus command token",
        /// Table or queue capacity outside hardware limits.
        Capacity=>"Venus capacity",
        /// Sequence-number space exhausted.
        Exhausted=>"Venus counter exhausted",
        /// Invalid integration policy.
        Config=>"Venus configuration",
        /// Invalid clock table or insufficient performance.
        Rate=>"Venus clock rate",
        /// Command queue has insufficient room. Retry after firmware progress.
        Full=>"Venus command queue full",
        /// Invalid combination of IOVAs, leases or session security modes.
        Protection=>"Venus protection context",
        /// Invalid DMA range or alignment.
        Mapping=>"Venus DMA mapping",
        /// DMA windows overlap.
        Overlap=>"Venus DMA overlap",
        /// Scratch or metadata does not fit.
        Workspace=>"Venus workspace too small",
        /// Codec settings are inconsistent.
        Parameters=>"Venus codec parameters",
        /// Geometry outside the selected engine limits.
        Geometry=>"Venus picture geometry",
        /// Invalid metadata plane or length.
        Metadata=>"Venus metadata",
        /// Buffer bounds or generation.
        Video(video::Error)=>"Venus video buffer {:?}",
        /// Invalid host command.
        Command(vidc_hfi::Error)=>"Venus command {:?}",
    }
    /// Unsupported engine configuration.
    pub enum Unsupported{
        /// Unexpected wrapper ID.
        Product(u32)=>"Venus wrapper {:#x}",
        /// Unsupported codec or direction.
        Codec=>"Venus codec",
        /// Unsupported raw layout.
        Format=>"Venus surface",
        /// Requested facility unavailable.
        Feature=>"Venus feature",
    }
    /// Firmware, resource or transport failure.
    pub enum Fault{
        /// Resource provider error.
        Power(hw::Kind)=>"Venus resource {:?}",
        /// Firmware initialization failed.
        Boot(u32)=>"Venus boot status {:#x}",
        /// Firmware watchdog.
        Watchdog=>"Venus watchdog",
        /// Shared queue header corrupted.
        Ring=>"Venus queue header",
        /// Bad incoming packet.
        Packet(vidc_hfi::Error)=>"Venus firmware packet {:?}",
        /// Message does not match an outstanding operation.
        Unexpected(vidc_hfi::MessageId)=>"Venus unexpected reply {:?}",
        /// Firmware returned a failure.
        Firmware(vidc_hfi::Status)=>"Venus firmware status {:?}",
        /// Unknown session ID.
        Session(u32)=>"Venus firmware session {}",
        /// Payload, extradata or address outside its live lease.
        Lease=>"Venus frame lease",
        /// Impossible buffer requirement.
        Requirements=>"Venus firmware buffer requirements",
        /// Unexpected system state transition.
        State=>"Venus state mismatch",
    }
}
