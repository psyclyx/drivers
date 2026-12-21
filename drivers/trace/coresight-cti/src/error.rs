//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// CTI is outside the requested lifecycle stage.
        State => "CTI is outside the requested lifecycle stage",
        /// Signal mask exceeds the implemented ports.
        Wiring => "Signal mask exceeds the implemented ports",
        /// Unconnected or reserved trigger.
        Trigger(u8) => "invalid CTI trigger {}",
        /// Channel outside the assigned matrix.
        Channel(u8) => "invalid CTI channel {}",
        /// Cannot pulse an asserted channel.
        Held => "Cannot pulse an asserted channel",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported cross trigger interface.
        Identity => "Unsupported cross trigger interface",
        /// Unsupported CTI trigger or channel count.
        Geometry => "Unsupported CTI trigger or channel count",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Trace trigger state changed.
        Context => "Trace trigger state changed",
        /// Cross trigger interface already active.
        Busy => "Cross trigger interface already active",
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
