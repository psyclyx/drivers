//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Asynchronous frequency transition.
        Rate => "Asynchronous frequency transition",
    }
    /// Request errors.
    pub enum Invalid {
        /// Domain inactive or outstanding fast vote.
        State => "Domain inactive or outstanding fast vote",
        /// Invalid ACPM domain.
        Domain => "Invalid ACPM domain",
        /// Unknown frequency level or member.
        Level => "Unknown frequency level or member",
        /// No supported operating point.
        Frequency => "No supported operating point",
        /// Ambiguous or invalid voltage margin.
        Margin => "Ambiguous or invalid voltage margin",
        /// Invalid DVFS identifier.
        Binding => "Invalid DVFS identifier",
        /// The CPU transition needs an online, awake cluster.
        Awake => "Cluster is not held awake",
        /// A sibling CPU has no active thermal monitoring.
        Thermal => "CPU thermal protection unavailable",
        /// Invalid constraint table.
        Table => "Invalid constraint table",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Fast requests unavailable for this domain.
        Async => "Fast requests unavailable for this domain",
    }
    /// Device faults.
    pub enum Fault {
        /// Malformed firmware voltage map.
        Map => "Malformed firmware voltage map",
        /// Malformed calibration table.
        Calibration(ect::Error) => "ECT {:?}",
        /// ACPM channel error.
        Transport(hw::Kind) => "ACPM {:?}",
        /// Firmware rejected DVFS command.
        Status(u32) => "DVFS status {:#x}",
        /// Unexpected DVFS response.
        Reply(u32) => "DVFS header {:#x}",
    }
}
pub(crate) fn bus(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
