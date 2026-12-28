//! What a request can be refused for.
hw::errors! {
    /// Nothing here waits.
    pub enum Wait {}
    /// Request errors.
    pub enum Invalid {
        /// No row for this clock, or it is registered already.
        Client => "Unknown or taken clock",
        /// The clock is not registered.
        Absent => "Clock not registered",
        /// More hardware blocks than the clock feeds, or none.
        Blocks => "Block count outside the clock's range",
        /// More resource manager instances or power states than exist.
        Voter => "No such resource manager vote",
        /// The clock's rates do not climb, or none runs at the nominal corner.
        Rates => "Unusable rate list",
        /// The clock needs a corner above the highest known one.
        Corner => "Corner above the rail's range",
        /// The ledger changed since the request was weighed.
        Stale => "Ledger changed since the request was weighed",
        /// The sum of all currents would reach the limit.
        Peak(u32) => "Peak current of {} mA",
    }
    /// There is no device to fail.
    pub enum Fault {}
}
