//! SPMI adapter errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Adapter stopped or busy.
        State=>"SPMI adapter state",
        /// Clock and data pins must be different.
        Wiring=>"SPMI wiring",
        /// Clock period must be positive.
        Timing=>"SPMI half period",
        /// Only four-bit SIDs are supported.
        Slave(u8)=>"SPMI slave {}",
        /// Address or transfer size outside the requested format.
        Span=>"SPMI transfer span",
    }
    /// Bus and target errors.
    pub enum Fault{
        /// GPIO adapter fault.
        Pin(hw::Kind)=>"SPMI GPIO {:?}",
        /// Target did not acknowledge a write.
        Nack=>"SPMI write NACK",
        /// First data frame with invalid parity.
        Parity(u8)=>"SPMI data parity at byte {}",
    }
}
pub(crate) fn pin(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Fault::Pin(kind).into(),
    }
}
