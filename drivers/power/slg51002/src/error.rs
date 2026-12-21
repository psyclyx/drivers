//! Probe, configuration, I²C and fault errors.
hw::errors! {
    /// Bounded rail readiness checks.
    pub enum Wait{
        /// Waiting for VOUT_OK on the stated one-based rail.
        Voltage(u8)=>"SLG51002 LDO{} voltage",
    }
    /// Invalid caller requests.
    pub enum Invalid{
        /// Reserved or ten-bit address.
        Address(u16)=>"invalid SLG51002 address {:#x}",
        /// A settling watchdog must have a nonzero polling interval.
        Interval=>"SLG51002 invalid polling interval",
        /// Unavailable in the current state.
        State=>"SLG51002 state does not allow operation",
        /// No selector in this channel's fuse limits satisfies the request.
        Voltage{rail:u8,min_uv:u32,max_uv:u32}=>"LDO{rail} cannot supply {min_uv}..={max_uv} uV",
        /// Invalid or non-writable initialization field.
        Patch(u16)=>"invalid SLG51002 field at {:#x}",
        /// Slot index or timing fields exceed the encoding.
        Slot(u8)=>"invalid SLG51002 slot {}",
        /// Logical pin outside this mode's address space.
        Pin(u8)=>"invalid SLG51002 pin {}",
        /// Active resources preclude power-down.
        Busy=>"SLG51002 outputs are active",
    }
    /// Unsupported operations and device mismatches.
    pub enum Unsupported{
        /// Caller requested a different pattern ID.
        Identity(u32)=>"unexpected SLG51002 pattern {:#x}",
        /// This programmed mode assigns the resource to another function.
        Mode=>"SLG51002 resource not available in this mode",
        /// This chip has no per-consumer load setting.
        Load=>"SLG51002 cannot program a load",
        /// Output voltage is controlled by the upstream supply.
        Bypass(u8)=>"LDO{} in bypass",
        /// Sequence controls are output-only.
        Input(u8)=>"SLG51002 pin {} is output-only",
    }
    /// Device and adapter faults.
    pub enum Fault{
        /// I²C transfer error.
        Bus(i2c::ErrorKind)=>"SLG51002 I²C error {:?}",
        /// External supply GPIO.
        Gpio=>"SLG51002 power GPIO failure",
        /// Software test access did not change as requested.
        TestMode=>"SLG51002 protected access state mismatch",
        /// Register failed readback.
        Verify(u16)=>"SLG51002 register {:#x} failed verification",
        /// Fuse limits form an invalid voltage range.
        Limits(u8)=>"invalid LDO{} selector limits",
        /// An effective voltage is outside the permitted range.
        Selector{rail:u8,selector:u8}=>"LDO{rail} selector {selector} outside limits",
        /// The live current limit was reached before VOUT_OK.
        Current(u8)=>"SLG51002 LDO{} in current limit",
    }
}

pub(crate) fn bus(e: impl i2c::BusError) -> Error {
    match e.bus_kind() {
        i2c::ErrorKind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
