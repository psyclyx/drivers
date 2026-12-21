//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// S7 power-on conversion.
        Ready => "Gauge ready after battery insertion or reset",
        /// QG resistance measurement.
        Esr => "QG resistance measurement",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid FIFO or sleep configuration.
        Sampling => "Invalid FIFO or sleep configuration",
        /// Threshold outside gauge range.
        Voltage => "Threshold outside gauge range",
        /// A previous reconfiguration drained data before it failed.
        Pending => "Consume the pending QG samples",
        /// Gauge needs initialization.
        State => "Gauge needs initialization",
        /// Invalid state of charge.
        Soc => "Invalid state of charge",
        /// Invalid battery table or open-circuit curve.
        Curve => "Invalid battery table or open-circuit curve",
        /// Invalid learning data or non-QG retention marker.
        History => "QG retained history",
        /// Invalid capacity.
        Capacity => "Invalid capacity",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unexpected SPMI peripheral.
        Type(u8) => "QG peripheral {:#x}",
        /// Unexpected current range.
        Range(u8) => "QG subtype {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// SPMI adapter failure.
        Bus(hw::error::Kind) => "SPMI {:?}",
        /// Missing or reset measurement.
        Sample => "Missing or reset measurement",
        /// Invalid FIFO count.
        Count(u8) => "FIFO count {}",
        /// Retained bits disagree with a completed write.
        Readback(u8) => "QG register {:#x} readback",
        /// No battery present.
        Missing => "No battery present",
        /// Invalid retained data.
        Record => "Invalid retained data",
    }
}
pub(crate) fn bus(e: impl spmi::BusError) -> Error {
    match e.bus_kind() {
        hw::error::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
