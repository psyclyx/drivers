//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// First conversion on all enabled secondary thermistors.
        Thermistors => "Thermistor conversion",
        /// Meter asynchronous snapshot.
        Snapshot => "Meter asynchronous snapshot",
        /// RTC_SCRATCH1 battery protection record.
        Retained => "RTC scratch readback",
    }
    /// Request errors.
    pub enum Invalid {
        /// PMIC inactive.
        State => "PMIC inactive",
        /// Reserved interrupt sources.
        Mask => "Reserved interrupt sources",
        /// GPIO index, mode or direction.
        Pin => "GPIO index, mode or direction",
        /// Invalid regulator for this PMIC.
        Rail => "Invalid regulator for this PMIC",
        /// Level exceeds the provider's operating points.
        Level(u16) => "Unsupported rail level {}",
        /// Unsupported regulator mode.
        Mode => "Unsupported regulator mode",
        /// Voltage window or ramp rate.
        Voltage => "Voltage window or ramp rate",
        /// Invalid routing or protection field.
        Setting => "Invalid routing or protection field",
        /// Time outside RTC range.
        Time => "Time outside RTC range",
        /// Meter channel or multiplexer.
        Channel => "Meter channel or multiplexer",
        /// Invalid sampling parameters.
        Sample => "Invalid sampling parameters",
        /// Invalid temperature or warning levels.
        Trip => "Invalid temperature or warning levels",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected chip revision.
        Id(u8) => "CHIPID {:#x}",
        /// Function absent on this chip.
        Bank => "Function absent on this chip",
    }
    /// Device faults.
    pub enum Fault {
        /// PMIC transport fault.
        Bus(i2c::ErrorKind) => "I²C {:?}",
        /// Mode, selector or meter register did not retain the requested value.
        Readback(u8) => "PMIC readback at {:#04x}",
        /// RTC contains invalid calendar data.
        Time => "RTC contains invalid calendar data",
        /// Counter wrap, invalid sums or an expired accounting interval.
        Interval => "Unusable meter interval",
        /// Meter sample unavailable.
        Sample => "Meter sample unavailable",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
