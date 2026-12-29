//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation requires another monitor state.
        State => "Operation requires another monitor state",
        /// No such active data set.
        Dataset => "No such active data set",
        /// General register unavailable.
        Register(u8) => "invalid GPR {}",
        /// Counter selector or mask exceeds hardware.
        Counter => "Counter selector or mask exceeds hardware",
        /// Trigger index exceeds hardware.
        Trigger => "Trigger index exceeds hardware",
        /// Invalid data set mode or integration options.
        Mode => "Invalid data set mode or integration options",
        /// Invalid signal range.
        Range => "Invalid signal range",
        /// Invalid continuous signal lane.
        Lane => "Invalid continuous signal lane",
        /// Counter must be disabled for write.
        Running => "Counter must be disabled for write",
        /// Peripheral retrieval mode required.
        Retrieval => "Peripheral retrieval mode required",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported monitor identity.
        Identity => "Unsupported monitor identity",
        /// Monitor lacks a requested data set.
        Dataset => "Monitor lacks a requested data set",
        /// Monitor skips the supplied mode-specific registers.
        Msr => "Monitor skips the supplied mode-specific registers",
        /// Ganging unavailable.
        Ganging => "Ganging unavailable",
        /// Register or field not published for this monitor generation.
        Register => "Register not published for this monitor",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Monitor active before takeover.
        Busy => "Monitor active before takeover",
        /// Counter changed during a split read.
        Unstable => "Counter changed during a split read",
    }
}
impl hw::AmbaVocab for Vocab {
    const NOT_PRIME_CELL: Unsupported = Unsupported::Identity;
}
pub(crate) fn access(e: coresight::Error) -> Error {
    if e == coresight::Error::Gone {
        Error::Gone
    } else {
        Fault::Component(e).into()
    }
}
