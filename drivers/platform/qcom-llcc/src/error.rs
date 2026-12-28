//! Controller errors and wait labels.
hw::errors! {
    /// What the driver waits for.
    pub enum Wait {
        /// Every bank has taken the slice command.
        Complete => "all banks to complete the slice command",
        /// No bank is in the old state any more.
        Settled => "the slice to leave its old state",
    }
    /// Request errors.
    pub enum Invalid {
        /// No such slice in the table.
        Slice(u8) => "no cache slice {}",
        /// The slice is not active.
        Inactive(u8) => "cache slice {} is not active",
        /// Too many holders of one slice.
        Holders(u8) => "too many holders of cache slice {}",
        /// A group member needs a fixed size within that of its parent.
        Group(u8) => "cache slice {} does not fit its group",
        /// Call `start` first.
        State => "cache controller not started",
        /// The pause between two looks is zero.
        Timing => "slice command wait without a pause",
        /// Staling distance over seven frames.
        Distance(u8) => "staling distance {}",
        /// CPU without a counter.
        Cpu(u8) => "no read counter for CPU {}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Another register layout.
        Version(u32) => "cache controller version {:#x}",
    }
    /// Hardware failures.
    pub enum Fault {
        /// The bank count is not what the caller mapped.
        Banks(u8) => "cache has {} banks",
    }
}
