//! Error vocabulary shared by the register, firmware and session paths.
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait {
        /// Firmware start handshake.
        Boot => "EVA firmware boot",
        /// System initialization reply.
        Init => "EVA system initialization",
        /// Any reply.
        Message => "EVA message",
        /// Reply to one session operation.
        Command => "EVA session command",
        /// Firmware ready for power collapse.
        Collapse => "EVA power collapse",
        /// Engine power switch under hardware control.
        Handoff => "EVA power handoff",
        /// Engines idle before power is removed.
        Idle => "EVA engines idle",
        /// A network-on-chip segment entering low power.
        Noc => "EVA NoC low power",
        /// Acknowledgement of a network-on-chip reset.
        NocReset => "EVA NoC reset",
        /// Debug bridge leaving low power.
        Bridge => "EVA debug bridge",
        /// Release of a power or clock vote.
        Release => "EVA resource release",
        /// Selection of the clock level.
        Rate => "EVA clock rate",
    }
    /// Caller, state or resource errors.
    pub enum Invalid {
        /// State disallows this operation.
        State => "EVA lifecycle state",
        /// An operation or buffer is still outstanding.
        Busy => "EVA operation outstanding",
        /// Unknown or stale session handle.
        Session => "EVA session",
        /// A table, session or lease count is outside the limits.
        Capacity => "EVA capacity",
        /// Integration policy cannot work.
        Config => "EVA configuration",
        /// Clock level or bandwidth outside the policy.
        Rate => "EVA clock level",
        /// Command queue has no room. Retry after firmware progress.
        Full => "EVA command queue full",
        /// DMA range or alignment.
        Mapping => "EVA DMA mapping",
        /// DMA windows overlap.
        Overlap => "EVA DMA overlap",
        /// Scratch memory of the firmware is too small for the concurrency.
        Workspace => "EVA work memory",
        /// Packet length, buffer count or descriptor position.
        Packet => "EVA packet",
        /// Data range outside the session memory.
        Range => "EVA buffer range",
    }
    /// Unsupported configuration.
    pub enum Unsupported {
        /// Interface version other than the configured one.
        Version(u32) => "EVA firmware interface {:#x}",
    }
    /// Firmware, resource or transport failure.
    pub enum Fault {
        /// Resource provider error.
        Power(hw::Kind) => "EVA resource {:?}",
        /// A power switch or clock branch stayed off.
        Supply(u32) => "EVA supply register {:#x}",
        /// Firmware start failed with this status.
        Boot(u32) => "EVA boot status {:#x}",
        /// Firmware watchdog.
        Watchdog => "EVA watchdog",
        /// Bus error with these interrupt sources.
        Bus(u32) => "EVA bus error {:#x}",
        /// Firmware reported a system error.
        System(u32) => "EVA system error {:#x}",
        /// An engine stopped answering the firmware.
        Hang => "EVA engine hang",
        /// Firmware reported a session error.
        Session(u32) => "EVA session error {:#x}",
        /// Firmware refused a command with this error.
        Rejected(u32) => "EVA command error {:#x}",
        /// Shared queue header corrupted.
        Ring => "EVA queue header",
        /// Malformed firmware message.
        Packet(vidc_hfi::Error) => "EVA firmware message {:?}",
        /// Reply without a matching operation.
        Unexpected(u32) => "EVA unexpected reply {:#x}",
    }
}
