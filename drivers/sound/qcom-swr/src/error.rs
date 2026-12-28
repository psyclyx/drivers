//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// SoundWire link state.
        Clock => "SoundWire link state",
        /// Write FIFO space.
        Transfer => "Write FIFO space",
        /// Command completion.
        Drain => "Command completion",
        /// Read response.
        Response => "Read response",
        /// Broadcast acknowledgment.
        Special => "Broadcast acknowledgment",
        /// Frame bank switch.
        Bank => "Frame bank switch",
        /// Channel prepare status.
        Port => "Channel prepare status",
        /// Peripheral enumeration.
        Enumerate => "Peripheral enumeration",
        /// Manager or bus reset.
        Reset => "Manager or bus reset",
        /// Automatic enumerator idle.
        Idle => "Automatic enumerator idle",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current controller state.
        State => "Operation invalid in current controller state",
        /// No distinct generation remains for new interrupt handles.
        Generation => "SoundWire enumeration generation exhausted",
        /// Invalid FIFO retry or port limits.
        Config => "Invalid FIFO retry or port limits",
        /// Missing, conflicting or invalid channel assignment.
        Mapping => "Missing, conflicting or invalid channel assignment",
        /// Insufficient live port slots.
        Slots => "Insufficient live port slots",
        /// Unsupported frame clock or SSP period.
        Clock => "Unsupported frame clock or SSP period",
        /// Invalid peripheral number.
        Peripheral => "Invalid peripheral number",
        /// Port number beyond controller capabilities.
        Port => "Port number beyond controller capabilities",
        /// Unbanked port change on active channels.
        Channel => "Unbanked port change on active channels",
        /// Data ports are active.
        Busy => "Data ports are active",
        /// Invalid interrupt source.
        Interrupt => "Invalid interrupt source",
        /// Invalid command address or identifier.
        Command => "Invalid command address or identifier",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown component revision.
        Version(u32) => "Unknown SWRM revision {:#x}",
        /// CPU1 command interface unavailable.
        Cpu => "CPU1 command interface unavailable",
        /// Clock stop mode zero unavailable.
        Mode => "Clock stop mode zero unavailable",
        /// PCM interface unavailable on selected port.
        Pcm => "PCM interface unavailable on selected port",
    }
    /// Device faults.
    pub enum Fault {
        /// Invalid controller capabilities.
        Parameters(u32) => "Invalid controller capabilities {:#x}",
        /// Unexpected active bank.
        Link => "Unexpected active bank",
        /// Command FIFO failure.
        Fifo(u32) => "Command FIFO failure {:#x}",
        /// Read command identifier mismatch.
        Tag(u8) => "Unexpected command identifier {}",
        /// Missing peripheral.
        Detached(u8) => "Missing peripheral {}",
        /// Unstable peripheral identity.
        Identity(u8) => "Invalid peripheral identity {}",
        /// Duplicate peripheral identity.
        Duplicate => "Duplicate peripheral identity",
        /// Automatic enumeration failed.
        Enumeration(u32) => "Automatic enumeration failed {:#x}",
        /// Hardware control register rejected setup.
        Clock => "Hardware control register rejected setup",
        /// Data port collision or clock mismatch.
        Collision(u32) => "Data port or link fault {:#x}",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const CLOCK: Error = Error::Invalid(Invalid::Clock);
