//! Errors.
hw::errors! {
    /// This driver waits for nothing but a lock, and that is bounded by
    /// [`Link::try_lock`](crate::Link::try_lock).
    pub enum Wait {}
    /// The caller's mistakes.
    pub enum Invalid {
        /// The region is too small for the table, or the size of an entry
        /// makes no sense.
        Region => "no room for the table",
        /// Every entry is taken.
        TableFull => "the table is full",
        /// Never a fence, or released.
        Handle => "no such fence",
        /// It was signalled before.
        Signalled => "the fence is signalled already",
        /// It is signalled by its parts.
        Joined => "a join is signalled by its parts",
        /// Not a status that ends a fence.
        Status(u32) => "{} does not end a fence",
        /// A join needs two different fences or more.
        Parts => "a join needs two different fences or more",
        /// A fence can be part of four joins.
        Parents => "the fence is part of too many joins",
        /// The processor itself is meant to do that.
        Core => "not for this processor",
    }
    /// What this driver does not do.
    pub enum Unsupported {}
    /// What went wrong on the other side.
    pub enum Fault {
        /// Somebody does not give this lock back. If a processor has
        /// crashed, [`recover`](crate::Table::recover) goes on with what was
        /// left.
        Lock(u16) => "lock {} is not given back",
        /// A free entry is not clear. It is not used again.
        Dirty(u16) => "free entry {} is not clear",
        /// Joins of joins of joins, deeper than anybody builds them.
        Depth => "joins are nested too deeply",
    }
}
