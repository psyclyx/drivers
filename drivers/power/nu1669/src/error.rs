//! Bus, firmware and protection errors.
use crate::Trip;
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Command buffer released by the firmware.
        Buffer=>"NU1669 command buffer",
        /// Programming access granted.
        Unlock=>"NU1669 memory unlock",
        /// Memory word written.
        Program=>"NU1669 memory write",
    }
    /// Caller errors.
    pub enum Invalid{
        /// Operation not allowed in this state.
        State=>"NU1669 is not in the required state",
        /// Ten-bit or reserved address.
        Address(u16)=>"invalid NU1669 address {:#x}",
        /// Limits that never trip or never allow power.
        Limits=>"invalid NU1669 limits",
        /// Output voltage outside the limit.
        Output(u16)=>"NU1669 output {} mV is outside the limit",
        /// Coefficient or message length.
        Length(usize)=>"invalid NU1669 data length {}",
        /// Firmware image shape.
        Image=>"invalid NU1669 firmware image",
    }
    /// Unknown silicon or firmware.
    pub enum Unsupported{
        /// Chip, hardware and customer identity.
        Identity(u16,u8,u8)=>"unsupported NU1669 identity {:#06x} {:#x} {:#x}",
    }
    /// Device failures.
    pub enum Fault{
        /// Adapter error.
        Bus(i2c::ErrorKind)=>"NU1669 I²C error {:?}",
        /// Power path stopped by a limit and confirmed open.
        Tripped(Trip)=>"NU1669 stopped by {:?}",
        /// The direct path did not close. Power was cut again.
        Refused=>"NU1669 did not enter direct charging",
        /// Power may still flow. Remove the supply and the RX enable signal.
        Unconfirmed=>"NU1669 power path is not confirmed open",
        /// RX enable GPIO rejected the level.
        Gpio=>"NU1669 RX enable GPIO failed",
        /// Register test pattern did not read back.
        Access=>"NU1669 register test failed",
        /// Version after programming differs from the image.
        Firmware(u8)=>"NU1669 firmware check returned {:#x}",
    }
}
pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
