//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// STM output drain.
        Idle => "STM output drain",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid port mapping or hardware event masks.
        Config => "Invalid port mapping or hardware event masks",
        /// Invalid trace source lifecycle.
        State => "Invalid trace source lifecycle",
        /// Stimulus port disabled or inaccessible.
        Port(u16) => "disabled STM port {}",
        /// Data packets require at least one byte.
        Size => "Data packets require at least one byte",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Not an Arm system trace macrocell.
        Identity => "Not an Arm system trace macrocell",
        /// Unsupported stimulus channel count.
        Ports => "Unsupported stimulus channel count",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// System trace macrocell already enabled or draining.
        Busy => "System trace macrocell already enabled or draining",
        /// System trace configuration changed.
        Context => "System trace configuration changed",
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
