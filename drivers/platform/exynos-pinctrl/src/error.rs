//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unknown bank or pin.
        Pin => "Unknown bank or pin",
        /// Wrong register window.
        Group => "Wrong register window",
        /// Alternate function outside 2 through 14.
        Mux(u8) => "invalid function {}",
        /// Drive strength outside X1 through X6.
        Drive(u8) => "invalid strength {}",
        /// Filter width exceeds six bits.
        Filter(u8) => "invalid filter width {}",
        /// Retention storage must cover every bank.
        Storage => "insufficient pin bank storage",
        /// Incorrect state for this operation.
        State => "Incorrect state for this operation",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Sleep operation unavailable for this bank.
        Sleep => "Sleep operation unavailable for this bank",
    }
    /// Device faults.
    pub enum Fault {
        /// A configuration field failed to latch at this byte offset.
        Readback(usize) => "pin field did not latch at {:#x}",
        /// Invalid interrupt service word.
        Service(u32) => "bad SVC {:#x}",
    }
}
