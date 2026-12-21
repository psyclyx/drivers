//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// CPU affinity transition.
        Affinity => "CPU affinity transition",
    }
    /// Request errors.
    pub enum Invalid {
        /// Wrong controller state.
        State => "Wrong controller state",
        /// Missing power-down entry or unexpected standby entry.
        Entry => "Missing power-down entry or unexpected standby entry",
        /// Unrepresentable power state.
        PowerState => "Unrepresentable power state",
        /// Invalid lowest affinity level.
        Level => "Invalid lowest affinity level",
        /// Vendor reset type out of range.
        Reset => "Vendor reset type out of range",
        /// Invalid memory range.
        Range => "Invalid memory range",
        /// Firmware rejected parameters.
        Parameters => "Firmware rejected parameters",
        /// Firmware rejected entry address.
        Address => "Firmware rejected entry address",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Incompatible firmware.
        Version(u32) => "incompatible PSCI version {:#x}",
        /// Function not supported.
        Function(u32) => "unsupported PSCI function {:#x}",
        /// No OS-initiated suspend coordination.
        Mode => "No OS-initiated suspend coordination",
    }
    /// Device faults.
    pub enum Fault {
        /// Conduit failed.
        Transport(hw::Kind) => "conduit failure {:?}",
        /// Firmware denied the transition.
        Denied => "Firmware denied the transition",
        /// CPU is already online.
        AlreadyOn => "CPU is already online",
        /// CPU start already pending.
        OnPending => "CPU start already pending",
        /// Firmware internal failure.
        Internal => "Firmware internal failure",
        /// CPU not present.
        NotPresent => "CPU not present",
        /// CPU disabled.
        Disabled => "CPU disabled",
        /// Unknown firmware error.
        Status(i64) => "firmware error {}",
        /// Invalid firmware result.
        Reply(u64) => "unexpected PSCI result {:#x}",
        /// Non-returning operation returned.
        Returned(u32) => "PSCI function {:#x} returned",
    }
}

pub(crate) fn transport(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Transport(k).into(),
    }
}
