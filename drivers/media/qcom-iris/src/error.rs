//! Error vocabulary shared by the register, firmware and session paths.
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait {
        /// Firmware start handshake.
        Boot => "Iris firmware boot",
        /// System initialization reply.
        Init => "Iris system initialization",
        /// Any reply or completion.
        Message => "Iris message",
        /// Reply to one session operation.
        Command => "Iris session command",
        /// Firmware ready for power collapse.
        Collapse => "Iris power collapse",
        /// Codec engines idle before power is removed.
        Idle => "Iris codec idle",
        /// A network-on-chip segment entering low power.
        Noc => "Iris NoC low power",
        /// Acknowledgement of a network-on-chip reset.
        NocReset => "Iris NoC reset",
        /// Debug bridge leaving low power.
        Bridge => "Iris debug bridge",
        /// Release of a power or clock vote.
        Release => "Iris resource release",
        /// Selection of the clock level.
        Rate => "Iris clock rate",
    }
    /// Caller, state or resource errors.
    pub enum Invalid {
        /// State disallows this operation.
        State => "Iris lifecycle state",
        /// An operation or buffer is still outstanding.
        Busy => "Iris operation outstanding",
        /// Unknown or stale session handle.
        Session => "Iris session",
        /// A table, queue or picture count is outside the limits.
        Capacity => "Iris capacity",
        /// Integration policy cannot work.
        Config => "Iris configuration",
        /// Clock level or bandwidth outside the policy.
        Rate => "Iris clock level",
        /// Command queue has no room. Retry after firmware progress.
        Full => "Iris command queue full",
        /// DMA range or alignment.
        Mapping => "Iris DMA mapping",
        /// DMA windows overlap.
        Overlap => "Iris DMA overlap",
        /// Work memory is too small for the declared limit.
        Workspace => "Iris work memory",
        /// Codec settings contradict each other.
        Parameters => "Iris codec parameters",
        /// Picture size outside the engine or the session limit.
        Geometry => "Iris picture geometry",
        /// Buffer bounds, ownership or generation.
        Video(video::Error) => "Iris video buffer {:?}",
        /// Host message could not be encoded.
        Command(vidc_hfi::Error) => "Iris command {:?}",
    }
    /// Unsupported configuration.
    pub enum Unsupported {
        /// Codec or direction.
        Codec => "Iris codec",
        /// Picture layout or depth.
        Format => "Iris surface",
        /// Protected content.
        Protection => "Iris protected session",
        /// Wrapper revision other than the configured one.
        Product(u32) => "Iris wrapper {:#x}",
    }
    /// Firmware, resource or transport failure.
    pub enum Fault {
        /// Resource provider error.
        Power(hw::Kind) => "Iris resource {:?}",
        /// Firmware start failed with this status.
        Boot(u32) => "Iris boot status {:#x}",
        /// Firmware watchdog.
        Watchdog => "Iris watchdog",
        /// Firmware reported a system error.
        System(u32) => "Iris system error {:#x}",
        /// Firmware reported a session error.
        Session(u32) => "Iris session error {:#x}",
        /// Firmware refused a command.
        Rejected(u32) => "Iris command {:#x} rejected",
        /// Shared queue header corrupted.
        Ring => "Iris queue header",
        /// Malformed firmware message.
        Packet(vidc_hfi::Error) => "Iris firmware message {:?}",
        /// Reply without a matching operation.
        Unexpected(u32) => "Iris unexpected reply {:#x}",
        /// Buffer description outside its live lease.
        Lease => "Iris buffer lease",
    }
}
