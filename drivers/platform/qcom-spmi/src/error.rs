//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Arbiter command completion.
        Done => "Arbiter command completion",
    }
    /// Request errors.
    pub enum Invalid {
        /// Adapter is stopped or busy.
        State => "Adapter is stopped or busy",
        /// Execution environment or channel count.
        Config => "Execution environment or channel count",
        /// Invalid length or page overflow.
        Transfer => "Invalid length or page overflow",
        /// Insufficient space for the enabled peripheral pages.
        Capacity => "Insufficient IRQ page capacity",
        /// Invalid SPMI interrupt bit.
        Irq => "Invalid SPMI interrupt bit",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Arbiter other than v5.
        Version(u32) => "unsupported PMIC arbiter {:#x}",
        /// Unmapped peripheral.
        Peripheral(u16) => "unmapped PPID {:#x}",
        /// Foreign write or IRQ owner.
        Owner(u16) => "foreign PPID {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// The PIC or PMIC rejected the requested line settings.
        IrqConfig => "Interrupt configuration did not latch",
        /// Command denied.
        Denied => "Command denied",
        /// Command failed.
        Failure => "Command failed",
        /// Command dropped.
        Dropped => "Command dropped",
    }
}
