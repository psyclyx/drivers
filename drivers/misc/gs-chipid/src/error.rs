//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unmapped cell or insufficient output capacity.
        Range => "Unmapped cell or insufficient output capacity",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown or unexpected silicon.
        Product(u32) => "Product {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// The product ID changed during the read.
        Changed => "The product ID changed during the read",
    }
}
