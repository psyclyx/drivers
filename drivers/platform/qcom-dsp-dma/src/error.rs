//! DMA mapping and transport errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation conflicts with the current controller state.
        State => "Operation conflicts with the current controller state",
        /// Invalid IOVA aperture or context tag.
        Window => "Invalid IOVA aperture or context tag",
        /// Invalid physical extent list.
        Pages => "Invalid physical extent list",
        /// Invalid DMA permissions.
        Permission => "Invalid DMA permissions",
        /// Overlapping DMA resources.
        Alias => "Overlapping DMA resources",
        /// No free slot or slot generation exhausted.
        Slots => "No free slot or slot generation exhausted",
        /// Unknown or stale DMA ticket.
        Ticket => "Unknown or stale DMA ticket",
    }
    /// Device faults.
    pub enum Fault {
        /// Domain rejected a mapping.
        Map(hw::Kind) => "Map rejected {:?}",
        /// Domain rejected an unmap.
        Unmap(hw::Kind) => "Unmap rejected {:?}",
        /// Translation invalidation failed.
        Invalidate(hw::Kind) => "Invalidation {:?}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const WINDOW: Error = Error::Invalid(Invalid::Window);
pub(crate) const TICKET: Error = Error::Invalid(Invalid::Ticket);
pub(crate) const PAGES: Error = Error::Invalid(Invalid::Pages);
pub(crate) const ALIAS: Error = Error::Invalid(Invalid::Alias);
pub(crate) fn transport(e: impl hw::error::BusError, f: fn(hw::Kind) -> Fault) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Error::Device(f(k)),
    }
}
