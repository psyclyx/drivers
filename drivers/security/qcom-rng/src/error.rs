//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// PRNG data available.
        Data => "PRNG data available",
    }
    /// Request errors.
    pub enum Invalid {
        /// PRNG outside the required state.
        State => "PRNG outside the required state",
    }
    /// Device faults.
    pub enum Fault {
        /// PRNG configuration failed to latch.
        Readback(usize) => "register {:#x} failed to latch",
        /// A true random source delivered a zero word.
        Zero => "TRNG delivered a zero word",
    }
}
