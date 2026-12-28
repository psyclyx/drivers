//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in current state.
        State => "Operation invalid in current state",
        /// Invalid hardware resources or PMIC identifiers.
        Config => "Invalid hardware resources or PMIC identifiers",
        /// Clock manager slot does not match active claim.
        Slot => "Clock manager slot does not match active claim",
        /// Resource in use.
        Busy => "Resource in use",
        /// Required SoundWire clock unavailable.
        Link => "Required SoundWire clock unavailable",
        /// Unsupported sample rate or clock family.
        Rate => "Unsupported sample rate or clock family",
        /// Invalid or inactive audio path.
        Path => "Invalid or inactive audio path",
        /// Invalid source, microphone or feedback path.
        Input => "Invalid source, microphone or feedback path",
        /// Gain out of range.
        Gain => "Gain out of range",
        /// ADC hold acknowledgment out of sequence.
        Hold => "ADC hold acknowledgment out of sequence",
        /// Invalid filter configuration.
        Filter => "Invalid filter configuration",
        /// Shared resource settings conflict.
        Conflict => "Shared resource settings conflict",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown digital codec ID.
        Version(u16) => "Unknown digital codec ID {:#06x}",
        /// Native clock requires the receive mux.
        Mux => "Native clock requires the receive mux",
        /// Haptic link, adaptive block, PCM headphones and paired receive clock need codec 2.8.
        Extension => "Resource needs codec 2.8",
    }
    /// Device faults.
    pub enum Fault {
        /// LPASS clock operation failed.
        Clock(hw::Kind) => "LPASS clock operation failed {:?}",
        /// Silicon or TX setup differs after resuming from retention.
        Retention => "Codec configuration lost during retention",
        /// A static field did not retain the requested value.
        Readback(usize) => "Codec readback mismatch at {:#x}",
        /// Receive mux rejected selection.
        Source => "Receive mux rejected selection",
    }
}
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const PATH_ERROR: Error = Error::Invalid(Invalid::Path);
pub(crate) const CONFLICT: Error = Error::Invalid(Invalid::Conflict);
pub(crate) const LINK: Error = Error::Invalid(Invalid::Link);
pub(crate) const RATE: Error = Error::Invalid(Invalid::Rate);
pub(crate) const INPUT: Error = Error::Invalid(Invalid::Input);
