//! ICP failures.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// Answer to the register handshake.
        Handshake=>"ICP handshake",
        /// First message of the firmware.
        Init=>"ICP initialization",
        /// Answer to a session command.
        Session=>"ICP session command",
        /// Readiness for power collapse.
        Collapse=>"ICP power collapse",
    }
    /// Invalid memory, arguments or call order.
    pub enum Invalid{
        /// Not valid in this state.
        State=>"invalid ICP state",
        /// Timed polls need a nonzero interval.
        Interval=>"invalid ICP poll interval",
        /// Shared memory too small, misaligned or past 32 bits.
        Shared=>"unusable ICP shared memory",
        /// Buffer empty or past 32 bits.
        Buffer=>"unusable ICP command buffer",
        /// Unknown session, or one that is busy or not configured.
        Session=>"invalid ICP session",
        /// Frame number already in flight.
        Request(u64)=>"ICP request {} is in flight",
        /// Empty or too long list of regions.
        Regions=>"invalid ICP region list",
        /// No free session or buffer slot.
        Slots=>"no free ICP slot",
        /// Command queue full. Drain the messages and try again.
        Full=>"ICP command queue is full",
        /// Frames in flight or a command without its answer.
        Busy=>"ICP is busy",
    }
    /// Failures of the firmware. The buffers stay inside until
    /// [`Controller::halted`](crate::Controller::halted).
    pub enum Fault{
        /// Rejected register handshake.
        Handshake(u32)=>"ICP handshake answered {}",
        /// Initialization failed with this code.
        Init(u32)=>"ICP initialization failed: {}",
        /// Watchdog bite.
        Watchdog=>"ICP watchdog bite",
        /// Queue index outside its ring.
        Index(u32)=>"ICP queue index {:#x}",
        /// Malformed message with this type.
        Message(u32)=>"malformed ICP message {:#x}",
        /// System error event with its first data word.
        System(u32)=>"ICP system error {:#x}",
    }
}
