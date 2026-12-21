//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unknown LPASS client slot.
        Slot => "Unknown LPASS client slot",
        /// Unknown clock or missing NPL parent.
        Mask => "Unknown clock or missing NPL parent",
        /// Reconcile or reset the provider first.
        State => "Reconcile or reset the provider first",
    }
    /// Device faults.
    pub enum Fault {
        /// LPASS gate operation failed.
        Gate(crate::Rejection) => "LPASS gate failed {:?}",
    }
}
