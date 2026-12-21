//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Missing or overlapping channel groups.
        Layout => "Missing or overlapping channel groups",
        /// Invalid performance monitor state.
        State => "Invalid performance monitor state",
        /// Non-increasing sample time.
        Time => "Non-increasing sample time",
        /// Invalid group target load.
        Target => "Invalid group target load",
        /// Invalid sample or delay interval.
        Tuning => "Invalid sample or delay interval",
        /// Invalid memory to internal bus map.
        Map => "Invalid memory to internal bus map",
        /// Invalid clock limits.
        Rate => "Invalid clock limits",
    }
    /// Device faults.
    pub enum Fault {
        /// Unexpected global enable bit.
        Enable(usize) => "PPC {} enable state",
    }
}
