//! Configuration, output and transport errors.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Software flash event has not yet returned to standby.
        Flash=>"LM3644 flash completion",
    }
    /// Invalid configuration or request.
    pub enum Invalid{
        /// Expected an ordinary seven-bit address.
        Address(u16)=>"LM3644 invalid address {:#x}",
        /// Call requires a different lifecycle state.
        State=>"LM3644 state does not allow operation",
        /// Neither channel was requested.
        Dark=>"LM3644 request has no active channels",
        /// Requested current outside the channel budget or hardware range.
        Current{led:u8,ua:u32}=>"LM3644 LED{led} cannot supply {ua} uA",
        /// Sum exceeds the supplied total.
        Total=>"LM3644 combined current budget exceeded",
        /// Hardware duration unsupported or exceeds the allowed range.
        Duration(u16)=>"LM3644 invalid flash duration {} ms",
        /// Invalid IVFM or temperature threshold.
        Threshold(u16)=>"LM3644 invalid threshold {} mV",
        /// A fallback current is missing or exceeds the primary current.
        Fallback(u8)=>"LM3644 incompatible TX current on LED{}",
    }
    /// Unsupported combinations.
    pub enum Unsupported{
        /// Unexpected chip ID.
        Identity(u8)=>"LM3644 unexpected device ID {:#x}",
        /// The external torch shares the thermistor input.
        Thermistor=>"LM3644 TORCH pin assigned to temperature sensing",
    }
    /// Transport and device faults.
    pub enum Fault{
        /// I²C operation failed.
        Bus(i2c::ErrorKind)=>"LM3644 I²C error {:?}",
        /// External enable line failed.
        Gpio=>"LM3644 enable GPIO failure",
        /// A configurable register did not match its intended value.
        Verify(u8)=>"LM3644 readback mismatch at {:#x}",
        /// A software flash ended without its expected timeout indication.
        Interrupted=>"LM3644 flash ended unexpectedly",
        /// An electrical or thermal fault was latched.
        Latched(u16)=>"LM3644 device flags {:#x}",
    }
}

pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
