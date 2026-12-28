//! Errors.
hw::errors! {
    /// What the driver has asked the SoCCP for. See
    /// [`Event::Unanswered`](crate::Event::Unanswered).
    pub enum Wait {
        /// The answer to the first message after it has started.
        Boot => "the fence processor to read the memory",
        /// The answer to a power request.
        Power => "the fence processor to change its power state",
    }
    /// The caller's mistakes, and "not now".
    pub enum Invalid {
        /// The memory is too small or not page aligned.
        Memory => "wrong shared memory",
        /// More fences or clients than the shared words can name.
        Config => "impossible configuration",
        /// No such client on this phone.
        Client => "no such client",
        /// It is registered already, or not at all.
        Registration => "the client is registered already, or not at all",
        /// The client has no receive queue to be told through.
        SendOnly => "the client cannot wait",
        /// Not in this state of the SoCCP.
        State => "not in this state of the fence processor",
        /// The SoCCP does not run, so nobody would signal the fence.
        NotReady => "the fence processor is not ready",
        /// The fence was released, or never was one.
        Fence => "no such fence",
        /// A fence with this context and number exists.
        Exists => "the fence exists already",
        /// Every entry is taken.
        TableFull => "the fence table is full",
        /// The reader has not taken what is in the queue.
        QueueFull => "the queue is full",
        /// The fence is not among the first two in the queue.
        NotQueued => "the fence is not at the head of the queue",
        /// A join of nothing.
        Empty => "a join needs a fence",
        /// A join of joins.
        Nested => "a join cannot wait for another join",
        /// A fence can be part of two joins.
        Parents => "the fence is part of too many joins",
        /// More references than were taken, or more votes withdrawn than
        /// given.
        Unbalanced => "nothing left to give back",
    }
    /// What this driver does not do.
    pub enum Unsupported {
        /// The debug interface's own clients.
        Validation => "validation clients",
    }
    /// What went wrong on the other side.
    pub enum Fault {
        /// A queue index makes no sense. Restart the SoCCP, or reset the
        /// client.
        Index(u32) => "wrong queue index {:#x}",
        /// A control message of a kind nobody knows.
        Message(u16) => "unknown control message {:#x}",
    }
}
