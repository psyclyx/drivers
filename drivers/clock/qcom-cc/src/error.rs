//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// XO counter sample window.
        Measure => "Debug counter window",
        /// PLL vote active.
        PllActive => "PLL vote active",
        /// PLL lock.
        PllLock => "PLL lock",
        /// PLL latch acknowledgement.
        Latch => "PLL latch acknowledgement",
        /// PLL acknowledgement release.
        Release => "PLL acknowledgement release",
        /// Root clock running.
        Root => "Root clock running",
        /// Root configuration update.
        Update => "Root configuration update",
        /// Branch to start.
        BranchOn => "Branch to start",
        /// Branch to halt.
        BranchOff => "Branch to halt",
        /// Memory power acknowledgement of a branch.
        Memory => "Branch memory power acknowledgement",
    }
    /// Request errors.
    pub enum Invalid {
        /// Measurement in progress or awaiting register restoration.
        Measuring => "Clock counter in use",
        /// Unassigned clock binding.
        Clock(u16) => "clock {}",
        /// Unassigned reset.
        Reset(u16) => "reset {}",
        /// Controller unavailable.
        State => "Controller unavailable",
        /// Invalid rate or divider.
        Rate => "Invalid rate or divider",
        /// Missing or out of range external source.
        Input => "Missing or out of range external source",
        /// Bad or duplicate clock slot.
        Owner => "Bad or duplicate clock slot",
        /// Invalid parent or clock configuration.
        Config => "Invalid parent or clock configuration",
        /// Incompatible requirements for a shared parent.
        Conflict => "Incompatible requirements for a shared parent",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Clock has no debug mux input.
        Measure(u16) => "no counter route for clock {}",
        /// Rate unavailable.
        Rate(u16) => "unsupported rate on clock {}",
        /// Gate has no controllable rate.
        Gate(u16) => "gate-only clock {}",
        /// The clock and resource manager hardware runs this clock.
        Managed(u16) => "clock {} belongs to the resource manager",
        /// Rate selected by serial engine.
        Dfs => "Rate selected by serial engine",
        /// Duty cycle not programmable.
        Duty => "Duty cycle not programmable",
    }
    /// Device faults.
    pub enum Fault {
        /// Voltage level change rejected.
        Voltage(hw::Kind) => "regulator {:?}",
        /// Clock control write did not latch.
        Readback(u32) => "readback {:#x}",
        /// PLL missing reference configuration.
        Pll => "PLL missing reference configuration",
        /// Reserved hardware mux selection.
        Parent => "Reserved hardware mux selection",
        /// Invalid firmware performance level.
        Dfs => "Invalid firmware performance level",
        /// Invalid memory period in picoseconds.
        Period => "Memory controller clock period is zero",
        /// Invalid hardware divider.
        Divider => "Invalid hardware divider",
        /// Invalid MND counter state.
        Ratio => "Invalid MND counter state",
    }
}
pub(crate) fn supply(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Voltage(k)),
    }
}
