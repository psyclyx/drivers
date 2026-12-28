//! Channel errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// The engine publishes its descriptor and acknowledges ours.
        Link => "link",
        /// Both ends of the channel open.
        Open => "channel open",
        /// The engine takes a message.
        Taken => "message taken",
        /// The engine answers.
        Reply => "reply",
        /// The engine acknowledges the end of the channel.
        Close => "channel close",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation invalid in the current state.
        State => "Operation invalid in the current state",
        /// Shared memory too small or misaligned.
        Memory => "Shared memory too small or misaligned",
        /// Empty message, or one that does not fit the mailbox.
        Length => "Empty message, or one that does not fit the mailbox",
        /// Receive buffer smaller than the reply.
        Buffer => "Receive buffer smaller than the reply",
        /// Log buffer outside the 32-bit address space.
        Address => "Log buffer outside the 32-bit address space",
    }
    /// Device faults.
    pub enum Fault {
        /// A mailbox outside the shared memory or over another structure.
        Mailbox => "Mailbox outside the shared memory or over another structure",
        /// A reply that is too short, or longer than its mailbox.
        Reply(u32) => "Reply of {} bytes",
        /// The engine refused a request.
        Status(u32) => "Status {:#x}",
        /// More log than the buffer holds.
        Log(u32) => "Log of {} bytes",
        /// The engine closed the channel.
        Closed => "The engine closed the channel",
    }
}
