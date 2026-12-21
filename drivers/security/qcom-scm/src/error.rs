//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// SCM busy.
        Busy => "SCM busy",
    }
    /// Request errors.
    pub enum Invalid {
        /// Transport unavailable.
        State => "Transport unavailable",
        /// Extended argument buffer too short, misaligned or overflowing.
        Scratch => "Extended argument buffer too short, misaligned or overflowing",
        /// Invalid SMCCC owner.
        Command => "Invalid SMCCC owner",
        /// Invalid retry interval.
        Timing => "Invalid retry interval",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Firmware lacks SMCCC32 and SMCCC64.
        Convention => "Firmware lacks SMCCC32 and SMCCC64",
        /// Firmware reports unsupported function.
        Function => "Firmware reports unsupported function",
        /// Argument or pointer does not fit convention.
        Width => "Argument or pointer does not fit convention",
    }
    /// Device faults.
    pub enum Fault {
        /// Monitor conduit error.
        Transport(hw::Kind) => "conduit {:?}",
        /// Firmware busy.
        Busy => "Firmware busy",
        /// Firmware needs additional continuation calls.
        Interrupted => "Firmware needs additional continuation calls",
        /// Secure monitor error.
        Firmware(i64) => "SMC status {}",
    }
}
