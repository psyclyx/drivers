//! Controller errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// No such client slot.
        Client(u8) => "client {}",
        /// No voltage satisfies the platform limits and every client.
        Voltage => "no common voltage",
        /// The loads add up to more than fits.
        Load => "load overflow",
        /// The rail has no corner that high.
        Level(u16) => "no corner at or above {}",
        /// The platform description contradicts itself.
        Config => "inconsistent rail description",
        /// The controller needs recovery.
        State => "rail needs recovery",
    }
    /// Missing resources.
    pub enum Unsupported {
        /// Not in the command database.
        Absent => "rail is not in the command database",
        /// The database assigns the rail to another accelerator.
        Accelerator => "rail belongs to another accelerator",
        /// A demand this kind of rail cannot meet.
        Demand => "demand does not apply to this kind of rail",
    }
    /// Device faults.
    pub enum Fault {
        /// Vote failed.
        Rpmh(hw::Kind) => "RPMh {:?}",
    }
}
pub(crate) fn fault(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Rpmh(k)),
    }
}
