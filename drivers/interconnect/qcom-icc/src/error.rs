//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Unknown node.
        Binding(u16) => "node {}",
        /// No directed route.
        NoRoute => "No directed route",
        /// Bad or duplicate client slot.
        Client => "Bad or duplicate client slot",
        /// Bandwidth sum overflowed.
        Overflow => "Bandwidth sum overflowed",
        /// Invalid clock or utilization policy.
        Policy => "Invalid clock or utilization policy",
        /// Controller not ready.
        State => "Controller not ready",
    }
    /// Device faults.
    pub enum Fault {
        /// Clock update failed.
        Clock(hw::Kind) => "clock {:?}",
        /// An arbitration field did not latch at this byte offset.
        Readback(usize) => "QoS readback at {:#x}",
        /// RPM update failed.
        Rpm(hw::Kind) => "RPM {:?}",
    }
}
pub(crate) fn bus(e: impl rpm::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Rpm(k)),
    }
}
pub(crate) fn clock(e: impl rpm::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(Fault::Clock(k)),
    }
}
