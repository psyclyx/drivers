//! I²C, tuning and lifecycle failures.
hw::errors! {
    /// Cleanup diagnostics.
    pub enum Wait{
        /// Failed to re-enter Disabled mode after an error.
        Disable=>"disable eUSB2 repeater",
    }
    /// Invalid setup or call order.
    pub enum Invalid{
        /// A non-reserved 7-bit address is required.
        Address=>"invalid repeater address",
        /// The tune register or field is invalid.
        Tune(u8)=>"invalid tune for register {:#x}",
        /// The rail is off or the adapter suspended.
        State=>"repeater inaccessible",
    }
    /// Hardware failures.
    pub enum Fault{
        /// The adapter or target failed a transfer.
        Bus(i2c::ErrorKind)=>"repeater I²C {:?}",
        /// A stable field did not latch the requested value.
        Readback{reg:u8,wanted:u8,got:u8}=>"repeater {reg:#x} wanted {wanted:#x}, got {got:#x}",
    }
}
