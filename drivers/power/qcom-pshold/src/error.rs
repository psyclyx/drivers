//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Firmware PS_HOLD handoff.
        Firmware => "Firmware PS_HOLD handoff",
    }
    /// Request errors.
    pub enum Invalid {
        /// Wrong PS_HOLD stage.
        State => "Wrong PS_HOLD stage",
        /// Shutdown does not take a restart reason.
        Request => "Shutdown does not take a restart reason",
        /// Missing or duplicate PMIC.
        Pmic => "Missing or duplicate PMIC",
        /// Disabled primary power route.
        Route => "Disabled primary power route",
        /// Invalid restart reason field.
        Slot => "Invalid restart reason field",
        /// PON index out of range.
        Index => "PON index out of range",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown PON peripheral.
        Page(u8) => "unknown PON peripheral {:#x}",
        /// Field not available on Gen3.
        Gen3 => "Field not available on Gen3",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI or storage error.
        Bus(hw::Kind) => "power bus {:?}",
        /// PON field readback mismatch.
        Field(u8) => "PON field {:#x} did not latch",
        /// Restart word did not latch.
        Imem => "Restart word did not latch",
        /// Persistent restart reason did not latch.
        Reason => "Persistent restart reason did not latch",
        /// Execution continued after deasserting PS_HOLD.
        Returned => "Execution continued after deasserting PS_HOLD",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
