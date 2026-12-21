//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Space for an audio command.
        Send => "Space for an audio command",
        /// Audio command reply.
        Reply => "Audio command reply",
        /// Output ring empty.
        Drain => "Output ring empty",
    }
    /// Request errors.
    pub enum Invalid {
        /// Command workspace too small.
        Workspace => "Command workspace too small",
        /// Incorrect control service.
        Service => "Incorrect control service",
        /// Incorrect command length.
        Length => "Incorrect command length",
        /// Unsupported PCM geometry.
        Format => "Unsupported PCM geometry",
        /// Invalid serial clock frequency or multiplier.
        Clock => "Invalid serial clock or multiplier",
        /// Invalid period or ring geometry.
        Buffer => "Invalid period or ring geometry",
        /// Invalid PDM selection.
        Microphones => "Invalid PDM selection",
        /// Invalid source, sink or ring ID.
        Port => "Invalid source, sink or ring ID",
        /// Invalid mixer setting.
        Control => "Invalid mixer setting",
        /// Invalid decoder configuration or metadata.
        Decoder => "Invalid decoder configuration or metadata",
        /// Operation invalid in the current state.
        State => "Operation invalid in the current state",
        /// Wrong stream direction.
        Direction => "Wrong stream direction",
        /// All command counters have unresolved replies.
        Exhausted => "Audio command counters exhausted",
        /// Stream counter overflow.
        Count => "Stream counter overflow",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unavailable entrypoint mode.
        Mode => "Unavailable entrypoint mode",
        /// Operation unavailable on this endpoint.
        Operation => "Operation unavailable on this endpoint",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport error.
        Transport(hw::Kind) => "Audio IPC {:?}",
        /// Malformed envelope.
        Envelope(aoc_command::Error) => "Audio header {:?}",
        /// Firmware command failure.
        Status(i16) => "AoC reply status {}",
        /// Untagged firmware status with older commands still outstanding.
        Ambiguous(i32) => "Unattributed AoC error {}",
        /// Four-byte error message.
        Short(i32) => "AoC error {}",
        /// Malformed audio payload length.
        Length => "Malformed audio payload length",
        /// Reply does not echo selector.
        Identity => "Reply does not echo selector",
        /// Invalid measurement, control value or PCM format.
        Format => "Invalid measurement, control value or PCM format",
        /// Inconsistent ring counters.
        Counter => "Inconsistent ring counters",
        /// Input ring overwritten.
        Overrun(u32) => "Lost {} bytes",
    }
}
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
pub(crate) fn envelope(e: aoc_command::Error) -> Error {
    Error::Device(Fault::Envelope(e))
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const LENGTH: Error = Error::Device(Fault::Length);
