//! Handoff and hardware failure vocabulary.
hw::errors! {
    /// Invalid configuration or lifecycle.
    pub enum Invalid{
        /// Invalid register location or recovery timing.
        Config=>"invalid EUD configuration",
        /// This transition is not available.
        State=>"EUD lifecycle",
        /// A sample belongs to a previous ownership interval.
        Epoch=>"stale EUD interrupt",
    }
    /// Hardware and provider failures.
    pub enum Fault{
        /// Atomic clock vote rejected.
        Clock(bool)=>"EUD AHB2PHY vote {} rejected",
        /// Secure firmware refused the transaction.
        Secure(hw::Kind)=>"EUD protected word {:?}",
        /// The remote mode manager still owns the PHY.
        Manager=>"EUD mode manager still active",
        /// A local posted register change did not take effect.
        Readback(usize)=>"EUD register {:#x} readback",
    }
}
