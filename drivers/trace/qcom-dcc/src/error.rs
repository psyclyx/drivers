//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Capture engine idle.
        Idle => "Capture engine idle",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation incompatible with current state.
        State => "Operation incompatible with current state",
        /// Unaligned, empty or overflowing counter window.
        Window => "Unaligned, empty or overflowing counter window",
        /// Counter read exceeds the permitted window.
        Span => "Counter read exceeds the permitted window",
        /// Missing, duplicate or invalid capture list.
        List => "Missing, duplicate or invalid capture list",
        /// Descriptor or result space exhausted.
        Capacity => "Descriptor or result space exhausted",
        /// Transaction timer exceeds six bits.
        Timeout => "Transaction timer exceeds six bits",
        /// Unaligned or unrepresentable SRAM region.
        Sram => "Unaligned or unrepresentable SRAM region",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// List count outside the supported register layout.
        Lists(u32) => "unsupported DCC list count {}",
        /// Hardware does not implement this list.
        Slot(u8) => "unavailable DCC list {}",
    }
    /// Device faults.
    pub enum Fault {
        /// Capture list is already in use.
        InUse(u8) => "DCC list {} busy",
        /// Lost ownership of a capture list.
        Ownership(u8) => "DCC list {} lost",
        /// Failed control readback.
        Write(usize) => "DCC register {:#x} rejected write",
        /// Descriptor readback mismatch.
        Program(u32) => "DCC SRAM word {} mismatch",
        /// Peripheral read failed.
        Bus(u8,u32) => "DCC list {} bus status {:#x}",
    }
}
