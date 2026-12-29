//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Vibrator LDO ready.
        Vreg => "Vibrator LDO ready",
    }
    /// Request errors.
    pub enum Invalid {
        /// The clock update was interrupted with the enables saved.
        TimeUpdate => "Retry the interrupted clock update",
        /// Block is not running.
        State => "Block is not running",
        /// GPIO number outside the PMIC.
        Pin => "GPIO number outside the PMIC",
        /// unsupported GPIO setting.
        Pad => "Unsupported power source or buffer",
        /// Invalid calendar time or outside the RTC range.
        Time => "Invalid calendar time or outside the RTC range",
        /// Voltage or play duration outside board range.
        Drive => "Voltage or play duration outside board range",
        /// Temperature trips out of range or order.
        Trip => "Temperature trips out of range or order",
        /// Invalid SDAM range.
        Range => "Invalid SDAM range",
        /// A reboot command without a restart reason.
        RestartCommand => "no restart reason for this command",
        /// Voltage adjustment index of the global or CPU rails above 7.
        Index(u8, u8) => "voltage index {} or {} above 7",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown peripheral subtype.
        Page(u8) => "unrecognized PMIC subtype {:#x}",
        /// A candidate SDAM page reported another peripheral type.
        Sdam(u8) => "expected SDAM, got PMIC type {:#x}",
        /// A stored restart reason outside the table.
        RestartReason(u8) => "unknown restart reason {:#x}",
        /// Read-only register or clock.
        ReadOnly => "Read-only register or clock",
    }
    /// Device faults.
    pub enum Fault {
        /// A control field or alarm deadline failed readback.
        Clock(u16) => "RTC readback failed on peripheral {:#x}",
        /// A PMIC GPIO register did not retain the requested fields.
        Pin(u8) => "GPIO control register {:#x}",
        /// PON pull or debounce field failed readback.
        Key(u8) => "PON control register {:#x}",
        /// Motor voltage or enable failed readback.
        Motor(u8) => "motor control register {:#x}",
        /// The vibration request expired during setup.
        Expired => "motor setup exceeded requested duration",
        /// SPMI transport.
        Bus(hw::error::Kind) => "SPMI {:?}",
        /// The PMIC did not latch a thermal control field.
        Control(u8) => "thermal control register {:#x}",
        /// Temperature provider failed.
        Sensor(hw::error::Kind) => "temperature acquisition {:?}",
        /// Unusable SDAM size.
        Size(u8) => "SDAM blocks {}",
        /// The voltage adjustment record did not take its value.
        Voltage(u8) => "voltage adjustment record {:#x}",
        /// The restart reason did not take its value.
        RestartReason => "restart reason did not latch",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
