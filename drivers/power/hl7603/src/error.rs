//! Settings, identity and bus errors.
hw::errors! {
    /// This device has no hardware waits.
    pub enum Wait{}
    /// Caller errors.
    pub enum Invalid{
        /// Not started.
        State=>"HL7603 is not running",
        /// Ten-bit or reserved address.
        Address(u16)=>"invalid HL7603 address {:#x}",
        /// Not a multiple of 50 mV from 2850 to 4400 mV, or above the
        /// ceiling.
        Output(u16)=>"invalid HL7603 output {} mV",
        /// Not a multiple of 500 mA from 4000 to 8500 mA.
        Current(u16)=>"invalid HL7603 current limit {} mA",
    }
    /// Unknown silicon.
    pub enum Unsupported{
        /// Identity register.
        Identity(u8)=>"unsupported HL7603 identity {:#x}",
    }
    /// Device failures.
    pub enum Fault{
        /// Adapter error.
        Bus(i2c::ErrorKind)=>"HL7603 I²C error {:?}",
        /// A register did not keep its value.
        Verify(u8)=>"HL7603 register {:#x} did not keep its value",
        /// Test mode is still open.
        TestMode=>"HL7603 test mode did not close",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
