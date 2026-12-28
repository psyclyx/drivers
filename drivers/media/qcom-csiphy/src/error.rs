//! Configuration, activation and hardware status errors.
hw::errors! {
    /// Bounded checks after lane control writes.
    pub enum Wait{
        /// Confirm the new enable bitmap.
        Enable(u8)=>"CSIPHY lane enable {:#04x}",
        /// Reference generator ready, revision 2.4.0.
        Refgen=>"CSIPHY reference generator",
    }
    /// Invalid parameters or sequencing.
    pub enum Invalid{
        /// A lane is used twice or paired with the wrong split clock.
        Mapping(u8)=>"invalid CSIPHY lane combination {:#04x}",
        /// No lane-protection field for this PHY index.
        Index(u8)=>"invalid CSIPHY index {}",
        /// Data or symbol rate cannot be zero.
        Rate=>"zero CSIPHY data rate",
        /// The selected mode cannot represent the settle counter.
        Settle(u64)=>"invalid CSIPHY settle counter {}",
        /// Source bitmap selects an absent sensor.
        Active(u8)=>"invalid CSIPHY source set {:#x}",
        /// A timed poll needs a nonzero interval.
        Interval=>"invalid CSIPHY polling interval",
        /// Call start or stop before continuing.
        State=>"invalid CSIPHY state",
    }
    /// Unsupported mode or frequency.
    pub enum Unsupported{
        /// This revision has separate C-PHY and D-PHY programming.
        Mixed=>"simultaneous C-PHY and D-PHY",
        /// No tuning point covers this C-PHY bandwidth.
        Rate(u64)=>"unsupported C-PHY data rate {}",
    }
    /// Changed hardware state.
    pub enum Fault{
        /// Secure monitor did not complete a lane transaction.
        Monitor(hw::Kind)=>"CSIPHY lane protection failed {:?}",
        /// The current enabled lanes differ from the last successful request.
        Lanes{expected:u8,observed:u8}=>"CSIPHY lanes {observed:#04x}, expected {expected:#04x}",
    }
}
