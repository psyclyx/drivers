//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid corrected fuse interval.
        Range => "Invalid corrected fuse interval",
    }
}
