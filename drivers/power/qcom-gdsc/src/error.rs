//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Power rail to turn on.
        On => "Power rail to turn on",
        /// Domain to collapse.
        Off => "Domain to collapse",
        /// Shared domain to lose every vote.
        Collapse => "Shared domain to lose every vote",
    }
    /// Request errors.
    pub enum Invalid {
        /// Domain unavailable.
        State => "Domain unavailable",
        /// Clock disable delay exceeds four bits.
        ClockWait => "Clock disable delay exceeds four bits",
        /// Hardware trigger unavailable.
        Trigger => "Hardware trigger unavailable",
        /// Only binary enable requests are supported.
        Level => "Invalid GDSC level",
        /// Unbalanced power reference.
        Count => "Unbalanced power reference",
        /// Clients still hold the domain.
        InUse => "Clients still hold the domain",
    }
    /// Device faults.
    pub enum Fault {
        /// Control bits did not latch.
        Readback(u32) => "GDSCR {:#x}",
    }
}
