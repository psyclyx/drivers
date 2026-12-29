//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Consistent RPMh master sample.
        Master => "Consistent RPMh master sample",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this state.
        State => "Operation invalid in this state",
        /// No new host session identifiers remain.
        Generation => "Sensor notification generation exhausted",
        /// Duplicate sensor or algorithm slot.
        Slot => "Duplicate sensor or algorithm slot",
        /// Sensor, source or algorithm that this chip has no slot for.
        Category => "No slot for this sensor, source or algorithm",
        /// Register list exceeds protocol capacity.
        Register => "Register list exceeds protocol capacity",
        /// Shared item too short.
        Memory => "Shared item too short",
        /// Insufficient event storage.
        Storage => "Insufficient event storage",
        /// Invalid brightness bands.
        Bands => "Invalid brightness bands",
        /// Invalid display frame.
        Frame => "Invalid display frame",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown display notification.
        Panel(u8) => "Display notification {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Firmware event count exceeds the shared array.
        Count(usize) => "Event count {}",
        /// Incomplete feedback event.
        Length => "Incomplete feedback event",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const MEMORY: Error = Error::Invalid(Invalid::Memory);
pub(crate) const SLOT: Error = Error::Invalid(Invalid::Slot);
pub(crate) const CATEGORY: Error = Error::Invalid(Invalid::Category);
pub(crate) const REGISTER: Error = Error::Invalid(Invalid::Register);
