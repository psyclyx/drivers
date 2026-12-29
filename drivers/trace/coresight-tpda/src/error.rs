//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid aggregator lifecycle.
        State => "Invalid aggregator lifecycle",
        /// Invalid trace port.
        Port(coresight::PortError) => "{}",
        /// Unsupported aggregator mode bits.
        Mode => "Unsupported aggregator mode bits",
        /// Flush request outside the active ports.
        Flush => "Flush request outside the active ports",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported trace aggregator.
        Identity => "Unsupported trace aggregator",
        /// Trace authorization denied.
        Access => "Trace authorization denied",
        /// Counter sizes or a frequency request, which this part does not document.
        Setting => "Counter sizes or frequency request on this aggregator",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Aggregator programming changed.
        Context => "Aggregator programming changed",
        /// An input is already active.
        Busy(u8) => "input {} already active",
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
impl From<coresight::PortError> for Invalid {
    fn from(e: coresight::PortError) -> Self {
        Self::Port(e)
    }
}
