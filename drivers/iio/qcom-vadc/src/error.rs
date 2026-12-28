//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// ADC end of conversion.
        Conversion => "ADC end of conversion",
        /// ADC TM configuration acceptance.
        Handshake => "ADC TM configuration acceptance",
        /// ADC mailbox taking the previous request.
        Mailbox => "ADC mailbox taking the previous request",
    }
    /// Request errors.
    pub enum Invalid {
        /// ADC channel or slave out of range.
        Channel => "ADC channel or slave out of range",
        /// Unsupported decimation or average count.
        Rate => "Unsupported decimation or average count",
        /// Unrepresentable hardware settling time.
        Delay => "Unrepresentable hardware settling time",
        /// ADC has not been started.
        State => "ADC has not been started",
        /// Invalid threshold or slot.
        Window => "Invalid threshold or slot",
        /// Invalid divider or scale input.
        Scale => "Invalid divider or scale input",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unsupported comparator count.
        Slots(u8) => "Comparator count {}",
        /// The mailbox has no request for a fresh calibration.
        Recalibration => "Fresh calibration through the mailbox",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI adapter failure.
        Bus(hw::error::Kind) => "SPMI {:?}",
        /// Conversion fault.
        Conversion(u8) => "ADC status {:#x}",
        /// Stable settings were not accepted by the peripheral at this offset.
        Settings(u8) => "ADC register {:#x} failed to latch",
        /// A TM5 comparator failed to mask a serviced threshold.
        Comparator(u8) => "ADC TM slot {} failed to mask",
        /// ADC returned invalid measurement.
        Data => "ADC returned invalid measurement",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
