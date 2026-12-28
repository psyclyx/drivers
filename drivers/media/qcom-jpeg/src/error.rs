//! JPEG block failures.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Reset acknowledgment.
        Reset=>"JPEG reset",
        /// End of a pass.
        Pass=>"JPEG pass",
        /// Stop acknowledgment.
        Stop=>"JPEG stop",
    }
    /// Invalid program, configuration or call order.
    pub enum Invalid{
        /// Not valid in this state.
        State=>"invalid JPEG state",
        /// Timed polls need a nonzero interval.
        Interval=>"invalid JPEG poll interval",
        /// A program word outside the block or on a register of the driver.
        Register(u32)=>"JPEG program writes register {:#x}",
        /// Empty, or more than 65535 writes.
        Program=>"invalid JPEG program length",
        /// Command buffer too small, or register base misaligned or past 24 bits.
        Commands=>"JPEG command list does not fit",
        /// Empty buffer.
        Buffer=>"unusable JPEG buffer",
    }
    /// Device-reported faults. [`Controller::abort`](crate::Controller::abort)
    /// returns the buffers.
    pub enum Fault{
        /// The block rejected the pass.
        Pass(u32)=>"JPEG error status {:#x}",
        /// Pass ended or acknowledged something nobody asked for.
        Unexpected(u32)=>"unexpected JPEG status {:#x}",
    }
}
