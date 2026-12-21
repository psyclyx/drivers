//! Endpoint errors.
hw::errors! {
    /// Bounded configuration waits.
    pub enum Wait{
        /// PCI command memory and master bits.
        Command=>"modem PCI command",
    }
    /// Invalid host settings or state.
    pub enum Invalid{
        /// Invalid call order.
        State=>"modem endpoint state",
        /// Doorbell outside BAR0.
        Doorbell=>"modem doorbell mapping",
        /// Invalid retry policy.
        Policy=>"modem endpoint retry policy",
        /// Unsupported vector count.
        Vectors=>"modem MSI count",
        /// Previous write needs reconciliation.
        Pending=>"modem doorbell unresolved",
        /// Unrecognized IRQ epoch.
        Stale=>"modem MSI generation",
    }
    /// Unsupported hardware.
    pub enum Unsupported{
        /// Different endpoint.
        Function=>"modem PCI function",
        /// No suitable MSI configuration.
        Msi=>"modem conventional MSI",
    }
    /// Device or bus fault.
    pub enum Fault{
        /// Failed snapshot or restore.
        Config(hw::pci::SaveError)=>"modem PCI settings {:?}",
        /// Missing or unstable PCI command bits.
        Command(u16)=>"modem PCI command {:#x}",
        /// Decoded memory BAR disagrees with the supplied mapping.
        Bar=>"modem PCI BAR0",
        /// Modem still needs link recovery.
        Link=>"modem link unavailable",
        /// Driver has reached its doorbell retry limit.
        Exhausted=>"modem doorbell retries",
        /// Host PM callback failure.
        Power(hw::Kind)=>"modem PCI power {:?}",
    }
}
pub(crate) fn snapshot(value: hw::pci::SaveError) -> Error {
    match value {
        hw::pci::SaveError::Gone => Error::Gone,
        other => Fault::Config(other).into(),
    }
}
