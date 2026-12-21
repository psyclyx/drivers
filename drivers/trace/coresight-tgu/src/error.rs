//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid trigger unit lifecycle.
        State => "Invalid trigger unit lifecycle",
        /// Unsupported trigger unit dimensions.
        Shape => "Unsupported trigger unit dimensions",
        /// Group register outside implemented range.
        Group => "Group register outside implemented range",
        /// Trigger condition outside implemented range.
        Condition => "Trigger condition outside implemented range",
        /// Compare entry outside implemented range.
        Compare => "Compare entry outside implemented range",
        /// Disconnected trigger interrupt.
        Line(u8) => "unknown line {}",
        /// Edge from a previous activation.
        Stale => "Edge from a previous activation",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported trigger unit.
        Identity => "Unsupported trigger unit",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Trigger unit already running.
        Busy => "Trigger unit already running",
        /// Trigger configuration failed readback.
        Write(usize) => "write rejected at {}",
        /// Trigger unit lost enable.
        Inactive => "Trigger unit lost enable",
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
