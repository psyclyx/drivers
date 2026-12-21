//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in this power state.
        State => "Operation invalid in this power state",
        /// Invalid or aliased power resources.
        Configuration => "Invalid or aliased power resources",
        /// Pending clock votes or a wake hold.
        Busy => "Pending clock votes or a wake hold",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// No permanent command wake hold.
        Permanent => "FPC-only wake hold",
        /// No Goodix optical interface.
        Optical => "No Goodix optical interface",
        /// No supported Goodix core rate.
        Rate => "No supported core clock rate",
        /// SPI clocks managed externally.
        Clocks => "SPI clocks managed externally",
    }
    /// Device faults.
    pub enum Fault {
        /// GPIO transfer failed.
        Gpio(hw::Kind) => "GPIO error {:?}",
        /// Regulator operation failed.
        Regulator(hw::Kind) => "Regulator error {:?}",
        /// Clock request failed.
        Clock(hw::Kind) => "Clock error {:?}",
    }
}

pub(crate) const CONFIG: Error = Error::Invalid(Invalid::Configuration);
pub(crate) const BUSY: Error = Error::Invalid(Invalid::Busy);
pub(crate) const STATE: Error = Error::Invalid(Invalid::State);

fn transfer(e: impl hw::error::BusError, fault: fn(hw::Kind) -> Fault) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(fault(k)),
    }
}
pub(crate) fn gpio(e: impl hw::error::BusError) -> Error {
    transfer(e, Fault::Gpio)
}
pub(crate) fn regulator(e: impl hw::error::BusError) -> Error {
    transfer(e, Fault::Regulator)
}
pub(crate) fn clock(e: impl hw::error::BusError) -> Error {
    transfer(e, Fault::Clock)
}
