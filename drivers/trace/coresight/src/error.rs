//! Common component management errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Component already held by this owner.
        Held => "Component already held by this owner",
        /// No component claim.
        Unclaimed => "No component claim",
    }
    /// Device faults.
    pub enum Fault {
        /// Claim register transport failure.
        Transport(hw::Kind) => "claim transport {:?}",
        /// Component already in use.
        Claimed(u32) => "claim tags {:#x}",
        /// Self-hosted claim lost.
        Lost(u32) => "claim changed to {:#x}",
        /// Component software lock remains set.
        Locked => "Component software lock remains set",
        /// A control field did not latch.
        Write(usize) => "control field at {:#x}",
    }
}
