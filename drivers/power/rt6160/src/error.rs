//! Transport, validation and update errors.
hw::errors! {
    /// Configuration or lifecycle violations.
    pub enum Invalid{
        /// Only ordinary seven-bit targets are supported.
        Address(u16)=>"invalid regulator address {:#x}",
        /// No selectable voltage satisfies the request.
        Voltage{min_uv:u32,max_uv:u32}=>"no regulator setting in {min_uv}..={max_uv} uV",
        /// The operation requires a different power state.
        State=>"regulator state does not allow operation",
    }
    /// Optional device qualification.
    pub enum Unsupported{
        /// Unexpected raw device ID.
        Identity(u8)=>"unexpected regulator identity {:#x}",
    }
    /// Device and adapter faults.
    pub enum Fault{
        /// Adapter error.
        Bus(i2c::ErrorKind)=>"regulator I²C error {:?}",
        /// Setting the external EN or VSEL GPIO failed.
        Gpio=>"regulator GPIO failure",
        /// Masked readback disagreed with the requested bits.
        Verify(u8)=>"regulator readback failed at {:#x}",
    }
}

pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
