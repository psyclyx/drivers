//! Invalid connections, absent facilities and provider failures.
use hw::{Kind, error::BusError};
hw::errors! {
    /// Configuration failures.
    pub enum Invalid {
        /// A signal is assigned to more than one function.
        Pin => "Duplicate pin",
        /// The interrupt trigger misses assertions.
        Trigger => "Wrong interrupt polarity",
        /// Active levels must be nonzero.
        Level => "Zero supply level",
        /// Mismatch between providers and supply requests.
        Providers => "Wrong provider count",
        /// Wrong electrical or IRQ state.
        State => "Operation out of sequence",
    }
    /// Missing optional connections.
    pub enum Unsupported {
        /// No external reset was declared.
        Reset => "No reset output",
    }
    /// Lower-layer failures.
    pub enum Fault {
        /// GPIO, regulator or host operation failed.
        Provider(Kind) => "Provider failed {:?}",
    }
}

pub(crate) fn provider(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Provider(k).into(),
    }
}
