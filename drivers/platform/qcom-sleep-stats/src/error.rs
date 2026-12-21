//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Two consistent SMEM scans.
        Stable => "Two consistent SMEM scans",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid sampling state.
        State => "Invalid sampling state",
        /// SMEM payload outside the mapping.
        Mapping => "SMEM payload outside the mapping",
        /// Overlapping records or repeated item identity.
        Duplicate => "Overlapping records or repeated item identity",
        /// Zero timer frequency.
        Frequency => "Zero timer frequency",
        /// No subsystem records.
        Empty => "No subsystem records",
        /// Unknown subsystem item.
        Source => "Unknown subsystem item",
    }
    /// Device faults.
    pub enum Fault {
        /// Timer read failed.
        Counter(hw::Kind) => "Timer read failed {:?}",
        /// Future timestamps or overflowing sleep total.
        Timeline => "Future timestamps or overflowing sleep total",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const MAPPING: Error = Error::Invalid(Invalid::Mapping);
pub(crate) const TIMELINE: Error = Error::Device(Fault::Timeline);
