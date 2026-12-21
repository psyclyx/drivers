//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid mport, counter unit, timer frequency or throttle.
        Config => "Invalid mport, counter unit, timer frequency or throttle",
        /// Invalid governor parameters.
        Tuning => "invalid bandwidth governor tuning",
        /// Complete the prior bandwidth request first.
        Pending => "outstanding bandwidth request",
        /// Wrong monitor state.
        State => "Wrong monitor state",
        /// Sampling window out of range.
        Window => "Sampling window out of range",
        /// Invalid crossing rate.
        Threshold => "Invalid crossing rate",
        /// IRQ belongs to a different port.
        Port => "IRQ belongs to a different port",
    }
    /// Device faults.
    pub enum Fault {
        /// Interconnect provider failed.
        Path(hw::Kind) => "interconnect error {:?}",
        /// Enable did not latch.
        Readback(u32) => "enable {:#x}",
        /// Out of range peak count.
        Count(u32) => "peak {:#x}",
    }
}
