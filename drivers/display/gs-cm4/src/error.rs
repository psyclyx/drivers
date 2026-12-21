//! Controller errors and wait labels.
hw::errors! {
    /// Display synchronization deadlines.
    pub enum Wait {
        /// Fresh TE edge and safe command interval.
        Command => "CM4 command time window",
        /// First TE edge after a DBV or HBM change.
        Backlight => "CM4 brightness settling",
    }
    /// Request errors.
    pub enum Invalid {
        /// Panel not in the expected state.
        State => "Panel not in the expected state",
        /// Brightness outside the 12-bit range.
        Level => "Brightness outside the 12-bit range",
        /// Incompatible refresh and frame insertion.
        Mode => "Incompatible refresh and frame insertion",
        /// Invalid edge timing.
        Timing => "Invalid edge timing",
        /// Clock or brightness update not finished.
        Pending => "Panel update not finished",
        /// Zero level supplied for an active voltage request.
        Supply => "Invalid active supply request",
        /// Outside the active image or misaligned with DSC slicing.
        Region => "Invalid update rectangle",
        /// Command sequence exceeds capacity.
        Sequence => "Command sequence exceeds capacity",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown FFC profile.
        Lane(u16) => "No FFC profile for {} Mbps",
        /// Invalid DSC config.
        Compression => "Invalid DSC config",
    }
    /// Device faults.
    pub enum Fault {
        /// Transport failure.
        Bus(hw::Kind) => "DSI host {:?}",
        /// GPIO operation failed.
        Gpio => "GPIO operation failed",
        /// Supply operation failed.
        Power(hw::Kind) => "Supply error {:?}",
        /// Wrong reply length.
        Short => "Wrong reply length",
        /// Unexpected display status.
        Status(u8) => "Power mode {:#x}",
        /// Out of range panel readback.
        Range => "Out of range panel readback",
    }
}
pub(crate) fn bus(e: impl dsi::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Bus(k)),
    }
}
