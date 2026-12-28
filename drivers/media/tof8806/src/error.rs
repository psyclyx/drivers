//! Configuration, application and transport errors.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// ENABLE.cpu_ready after a wake-up.
        CpuReady=>"TOF8806 processor ready",
        /// The ROM application published its identifier.
        Application=>"TOF8806 application start",
        /// The application took a command.
        Command=>"TOF8806 command acknowledge",
        /// A result page.
        Frame=>"TOF8806 result",
        /// The crosstalk calibration.
        Calibration=>"TOF8806 factory calibration",
    }
    /// Invalid configuration or request.
    pub enum Invalid{
        /// Expected an ordinary seven-bit address.
        Address(u16)=>"TOF8806 invalid address {:#x}",
        /// The call requires a different lifecycle state.
        State=>"TOF8806 state does not allow operation",
        /// Periods are 0 (single) or 5 to 201 ms.
        Period(u8)=>"TOF8806 invalid period {} ms",
        /// A bit field does not hold the value.
        Field=>"TOF8806 measurement field out of range",
        /// A stored record does not carry identifier 2.
        Record(u8)=>"TOF8806 record identifier {:#x}",
        /// The low threshold is above the high one.
        Thresholds=>"TOF8806 thresholds are inverted",
    }
    /// Unsupported parts.
    pub enum Unsupported{
        /// Unexpected chip ID.
        Identity(u8)=>"TOF8806 unexpected device ID {:#x}",
    }
    /// Transport and device faults.
    pub enum Fault{
        /// I²C operation failed.
        Bus(i2c::ErrorKind)=>"TOF8806 I²C error {:?}",
        /// External enable line failed.
        Gpio=>"TOF8806 enable GPIO failure",
        /// The application entered its error state on a command.
        Application(u8)=>"TOF8806 application error, status {:#x}",
        /// The result page holds something else.
        Content(u8)=>"TOF8806 unexpected page {:#x}",
    }
}

pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
