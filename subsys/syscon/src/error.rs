//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unaligned or unmapped register.
        Offset(usize) => "Register {:#x}",
    }
}
