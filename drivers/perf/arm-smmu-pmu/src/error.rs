//! Controller errors.
use hw::error::BusError;
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// The counters are not running, or running already.
        State => "Operation requires another state",
        /// Mapping shorter than the registers.
        Window => "Mapping shorter than the registers",
        /// There is no such counter group.
        Group(u8) => "no counter group {}",
        /// The handle belongs to no open event.
        Id => "Event is not open",
        /// All counters of the group are taken.
        Full => "All counters of the group are taken",
        /// Another event of the group uses another stream filter.
        Filter => "Counter group uses another stream filter",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// The SMMU does not count this event.
        Event(u16) => "event {:#x} is not implemented",
        /// More counters, or of another size, than the driver handles.
        Layout(u32) => "counter configuration {:#x}",
    }
    /// Device faults.
    pub enum Fault {
        /// The configuration register changed while running.
        Changed(u32) => "counter configuration became {:#x}",
        /// The secure monitor refused or lost a register write.
        Monitor(hw::Kind) => "secure register write {:?}",
    }
}
/// A lost monitor is a lost device here.
pub(crate) fn monitor(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Monitor(k).into(),
    }
}
