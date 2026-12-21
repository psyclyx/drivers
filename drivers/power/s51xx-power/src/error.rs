//! Driver errors.
use crate::{Request, Signal};
use hw::{Kind, error::BusError};

hw::errors! {
    /// Bounded sideband waits.
    pub enum Wait{
        /// Modem asserted CP2AP_WAKEUP.
        Wake=>"CP wake",
        /// Modem warm-reset indication.
        Warm=>"CP warm reset",
        /// Shutdown grace interval.
        Active=>"CP active",
    }
    /// Invalid host requests.
    pub enum Invalid{
        /// Current stage does not allow the operation.
        State=>"CP power state",
        /// Another operation has been started.
        Busy=>"CP power operation in progress",
        /// Pending external operation needs reconciliation.
        Pending=>"CP provider operation unresolved",
        /// Snapshot from an earlier IRQ configuration.
        Stale=>"CP interrupt generation",
        /// Duplicate GPIO.
        Pin(Signal)=>"CP reused pin {:?}",
        /// Invalid timing or flag combination.
        Policy=>"CP policy",
        /// Shared region assignment outside the domain.
        Region(usize)=>"CP mapping {}",
        /// Internal sequence limit.
        Sequence=>"CP sequence length",
    }
    /// Optional hardware.
    pub enum Unsupported{
        /// GPIO absent on this integration.
        Signal(Signal)=>"CP line {:?}",
        /// Feature disabled.
        Policy=>"CP optional feature",
    }
    /// Hardware failures.
    pub enum Fault{
        /// Host-supplied operation failed.
        Provider(Request,Kind)=>"CP request {:?} ({:?})",
        /// GPIO transport failed.
        Pin(Signal,Kind)=>"CP line {:?} ({:?})",
        /// GPIO readback disagreed with the requested level.
        Readback(Signal)=>"CP line readback {:?}",
        /// A previously booted peer deasserted PHONE_ACTIVE.
        Crash=>"CP no longer active",
        /// Software page-table update failed.
        Mapping(usize,Kind)=>"CP mapping {} ({:?})",
        /// IOMMU invalidation failed.
        Invalidate(Kind)=>"CP invalidation {:?}",
    }
}
pub(crate) fn adapter<E: BusError>(err: E, fault: impl FnOnce(Kind) -> Fault) -> Error {
    match err.bus_kind() {
        Kind::Gone => Error::Gone,
        k => fault(k).into(),
    }
}
