//! Controller errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// The link is off, or a failure has not been recovered.
        State => "Operation requires another link state",
        /// Mapping shorter than the registers.
        Window => "Mapping shorter than the registers",
        /// Unconnected input or unbalanced users.
        Port(coresight::PortError) => "{}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// The component is no trace NoC.
        Identity => "Component is no trace NoC",
        /// An interconnect NoC generates no packets of its own.
        Packets => "Link generates no packets of its own",
    }
    /// Device faults.
    pub enum Fault {
        /// A register access failed.
        Component(coresight::Error) => "component {}",
    }
}
impl hw::AmbaVocab for Vocab {
    const NOT_PRIME_CELL: Unsupported = Unsupported::Identity;
}
/// A lost component is a lost device here.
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
