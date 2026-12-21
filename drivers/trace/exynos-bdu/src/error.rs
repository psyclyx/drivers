//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid BDU lifecycle.
        State => "Invalid BDU lifecycle",
        /// Invalid TREX trace point.
        Point(u8) => "invalid trace point {}",
        /// TREX input selector overflows the hardware field.
        Index => "TREX input selector overflows the hardware field",
        /// Unaligned TREX register.
        Register => "Unaligned TREX register",
        /// Address or ignore mask exceeds 36 bits.
        Address => "Address or ignore mask exceeds 36 bits",
    }
    /// Device faults.
    pub enum Fault {
        /// TREX system register failure.
        Selector(hw::Kind) => "TREX {:?}",
        /// BDU or TREX point already in use.
        Busy => "BDU or TREX point already in use",
        /// TREX selection changed externally.
        Conflict => "TREX selection changed externally",
        /// Register failed readback.
        Write(usize) => "write rejected at {}",
    }
}
pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Selector(k).into(),
    }
}
