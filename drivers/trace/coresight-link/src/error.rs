//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Link lifecycle does not allow this operation.
        State => "Link lifecycle does not allow this operation",
        /// Unknown port.
        Port(u8) => "invalid trace port {}",
        /// Invalid link configuration.
        Config => "Invalid link configuration",
        /// Port use count overflow.
        Overflow => "Port use count overflow",
        /// No live path through the selected port.
        Unused => "No live path through the selected port",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Not the expected trace link.
        Identity => "Not the expected trace link",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Active ports or link settings changed.
        Context => "Active ports or link settings changed",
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
