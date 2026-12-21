//! EEPROM configuration, transport and verification errors.

hw::errors! {
    /// Bounded acknowledge poll.
    pub enum Wait{
        /// The target may NACK until its write cycle has completed.
        Ready(u32)=>"EEPROM ready at byte {}",
    }
    /// Invalid configuration or request.
    pub enum Invalid{
        /// No transaction is legal in this state.
        State=>"EEPROM unavailable",
        /// Seven-bit base address with low bank bits clear required.
        Base(u16)=>"invalid EEPROM bank-zero address {:#x}",
        /// Page size must be a representable power of two.
        Page(u16)=>"invalid EEPROM page size {}",
        /// Invalid maximum transfer size.
        Limit(u16)=>"invalid EEPROM I/O limit {}",
        /// The request extends past the selected chip.
        Range{offset:u32,len:usize}=>"EEPROM range at {offset} with {len} bytes",
    }
    /// Caller restrictions.
    pub enum Unsupported{
        /// Writes are disabled for this EEPROM.
        ReadOnly=>"EEPROM opened read-only",
    }
    /// Transport or device errors.
    pub enum Fault{
        /// I²C transport.
        Bus(i2c::ErrorKind)=>"EEPROM I²C error {:?}",
        /// A byte did not read back as programmed.
        Verify(u32)=>"EEPROM verification failed at byte {}",
    }
}

pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
