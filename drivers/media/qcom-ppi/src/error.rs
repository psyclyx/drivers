//! Configuration, lifecycle and bridge failures.
hw::errors! {
    /// Reset completion.
    pub enum Wait{
        /// Reset-done status latch.
        Reset=>"PPI reset",
    }
    /// Invalid lifecycle operation.
    pub enum Invalid{
        /// Timed polling requires a nonzero interval.
        Interval=>"invalid PPI poll interval",
        /// Bridge not in the expected state.
        State=>"invalid PPI state",
        /// Shared references still exist.
        Busy(u16)=>"PPI has {} users",
        /// The user counter is full.
        Limit=>"too many PPI users",
    }
    /// Revision restrictions.
    pub enum Unsupported{
        /// Optional exact ID failed to match.
        Version(u32)=>"unsupported PPI version {:#x}",
    }
    /// Hardware-reported faults.
    pub enum Fault{
        /// A FIFO overflow disabled forwarding.
        Overflow(u8)=>"PPI FIFO overflow mask {:#x}",
        /// Mode and enable bits did not latch.
        Config(u32)=>"PPI module configuration {:#x}",
    }
}
