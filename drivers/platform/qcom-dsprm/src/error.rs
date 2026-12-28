//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// CDSP version announcement.
        Version => "CDSP version announcement",
        /// CDSP service exchange.
        Command => "CDSP service exchange",
        /// ADSP manual vote response.
        Vote => "ADSP manual vote response",
        /// Stable system monitor data.
        Stats => "Stable system monitor data",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid service phase.
        State => "Invalid service phase",
        /// Invalid host resource settings.
        Settings => "Invalid host resource settings",
        /// Invalid VTCM partition map.
        Table => "Invalid VTCM partition map",
        /// Insufficient storage.
        Space => "Insufficient storage",
        /// Invalid vote count.
        Count => "Invalid vote count",
        /// Invalid resource command.
        Command => "Invalid resource command",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// VTCM requires version two.
        Vtcm => "VTCM requires version two",
        /// Ending processes requires version three.
        Kill => "Ending processes requires version three",
        /// Power corner controls unavailable.
        Limit => "Power corner controls unavailable",
        /// Power statistics unavailable.
        Stats => "Power statistics unavailable",
    }
    /// Device faults.
    pub enum Fault {
        /// Endpoint failure.
        Transport(hw::Kind) => "DSP transport {:?}",
        /// Local resource update failed.
        Hardware(hw::Kind) => "Resource update {:?}",
        /// Malformed compute DSP frame.
        Wire => "Malformed compute DSP frame",
        /// DSP restarted with a pending command.
        Restart => "DSP restarted with a pending command",
        /// VTCM configuration rejected.
        Vtcm(u32) => "VTCM result {:#x}",
        /// Permission to end processes rejected.
        Kill(u32) => "PD kill result {:#x}",
        /// Malformed system monitor feature.
        Stats => "Malformed system monitor feature",
        /// Malformed QMI response.
        Service(qmi::ServiceError) => "Vote response {:?}",
        /// ADSP vote rejected.
        Vote(qmi::Status) => "Vote status {:?}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const SETTINGS: Error = Error::Invalid(Invalid::Settings);
pub(crate) const TABLE: Error = Error::Invalid(Invalid::Table);
pub(crate) const WIRE: Error = Error::Device(Fault::Wire);
pub(crate) const STATS: Error = Error::Device(Fault::Stats);
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
pub(crate) fn hardware(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Hardware(k)),
    }
}
