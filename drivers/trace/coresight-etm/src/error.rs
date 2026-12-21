//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Trace unit idle.
        Idle => "Trace unit idle",
        /// Trace unit active.
        Active => "Trace unit active",
        /// Trace power management stable.
        Stable => "Trace power management stable",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid trace unit lifecycle.
        State => "Invalid trace unit lifecycle",
        /// Trace ID missing or exceeds available bits.
        Id => "Trace ID missing or exceeds available bits",
        /// Invalid or mixed comparator configuration.
        Filter => "Invalid or mixed comparator configuration",
        /// Trigger resource exceeds detected hardware.
        Resource => "Trigger resource exceeds detected hardware",
        /// Invalid trace feature combination.
        Option => "Invalid trace feature combination",
        /// Invalid synchronization or cycle interval.
        Interval => "Invalid synchronization or cycle interval",
        /// Invalid context selector or byte mask.
        Context => "Invalid context selector or byte mask",
        /// Invalid register offset.
        Encoding(usize) => "trace register {:#x}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported trace unit architecture.
        Architecture => "Unsupported trace unit architecture",
        /// Trace authorization absent.
        Access => "Trace authorization absent",
        /// Trace option not implemented.
        Feature => "Trace option not implemented",
        /// Resource count exceeds architecture.
        Size => "Resource count exceeds architecture",
        /// Trace filter controls unavailable.
        Filter => "Trace filter controls unavailable",
        /// OS context is locked by the host.
        Lock => "OS context is locked by the host",
    }
    /// Device faults.
    pub enum Fault {
        /// CPU filter did not accept the requested fields.
        Filter => "trace filter changed",
        /// CoreSight component ownership failure.
        Component(coresight::Error) => "component {}",
        /// CPU register transaction failed.
        Bus(hw::Kind) => "system register {:?}",
        /// Trace unit or filter is already active.
        Busy => "Trace unit or filter is already active",
        /// Programming failed readback.
        Write(usize) => "trace register {:#x}",
        /// Trace unit capabilities changed during suspend.
        Changed => "Trace unit capabilities changed during suspend",
    }
}
pub(crate) fn access(e: coresight::Error) -> Error {
    if e == coresight::Error::Gone {
        Error::Gone
    } else {
        Fault::Component(e).into()
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
