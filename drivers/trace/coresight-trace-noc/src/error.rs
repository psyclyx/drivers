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
coresight::component_errors!(Identity);
impl From<coresight::PortError> for Invalid {
    fn from(e: coresight::PortError) -> Self {
        Self::Port(e)
    }
}
