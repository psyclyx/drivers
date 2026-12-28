//! Controller errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// The monitor is running or has no program.
        State => "Operation requires another monitor state",
        /// Mapping shorter than the register image.
        Window => "Mapping shorter than the register image",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// The firmware lists no such monitor.
        Absent => "Firmware lists no such monitor",
    }
    /// Device faults.
    pub enum Fault {
        /// The firmware failed or refused a request.
        Firmware(hw::Kind) => "firmware {:?}",
        /// The firmware describes a window that cannot hold the registers.
        Record(u32) => "window of {} bytes",
    }
}
/// The provider's lost device is a lost device here.
pub(crate) fn firmware(e: hw::Kind) -> Error {
    if e == hw::Kind::Gone {
        Error::Gone
    } else {
        Fault::Firmware(e).into()
    }
}
