//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Touch bus command publication.
        Publication => "Touch bus command publication",
        /// Host bus acquisition.
        Request => "Host bus acquisition",
        /// Host bus release.
        Release => "Host bus release",
    }
    /// Request errors.
    pub enum Invalid {
        /// Registration capacity outside 1 through 32.
        Config => "Registration capacity outside 1 through 32",
        /// Operation invalid in this state.
        State => "Operation invalid in this state",
        /// An owner change or user is still active.
        Busy => "An owner change or user is still active",
        /// Empty wake contact area or zero first-frame timer.
        Tracking => "Invalid wake contact tracking policy",
        /// No free registration.
        Full => "No free registration",
        /// Invalid or expired registration.
        User => "Invalid or expired registration",
        /// Registration counter exhausted.
        Epoch => "Registration counter exhausted",
        /// Host ownership is unconfirmed for this user.
        Ownership => "Host ownership is unconfirmed for this user",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown event operation.
        Operation(u32) => "Unknown operation {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// Malformed event length.
        Length(usize) => "Invalid event length {}",
        /// Malformed wake flag.
        Flag(u8) => "Invalid wake flag {}",
        /// Touch bus transport fault.
        Transport(hw::Kind) => "Transport fault {:?}",
        /// Peer rejected an ownership change.
        Rejected(i32) => "Hub status {}",
        /// The receive queue remained busy for the caller's entire budget.
        Backlog => "Receive queue did not drain",
        /// Sensor hub reset during negotiation.
        Reset => "Sensor hub reset during negotiation",
    }
}

pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const USER: Error = Error::Invalid(Invalid::User);
pub(crate) fn transport(e: impl ipc::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Transport(k)),
    }
}
