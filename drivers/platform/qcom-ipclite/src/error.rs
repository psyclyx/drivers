//! Errors.
hw::errors! {
    /// What a wait was for.
    pub enum Wait {
        /// A lock in shared memory.
        Lock => "a shared lock",
    }
    /// The caller's mistakes, and "not now".
    pub enum Invalid {
        /// Not started, or stopped.
        Stopped => "the shared memory is not set up",
        /// The memory is too small or not page aligned.
        Memory => "wrong shared memory",
        /// This processor takes no part.
        Host => "no such processor",
        /// It has not answered since the start or its last crash.
        NotReady => "the processor is not ready",
        /// It has not taken what is in the queue.
        Full => "the queue is full",
        /// Only 256 locks.
        LockIndex => "no such lock",
        /// Somebody else holds it, or nobody.
        NotOwner => "the lock is not ours",
    }
    /// What this driver does not do.
    pub enum Unsupported {
        /// Features are missing without which other rules apply.
        Features(u64) => "features {:#x}",
    }
    /// What went wrong on the other side.
    pub enum Fault {
        /// A queue index makes no sense. [`recover`](crate::Controller::recover)
        /// the processor.
        Index(u8) => "wrong queue index from processor {}",
    }
}
