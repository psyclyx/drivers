use hw::error::BusError;
hw::errors! {
    /// Rejected plan or state transition.
    pub enum Invalid{
        /// Invalid firmware or client mapping.
        Grant=>"GCIP memory grant",
        /// Malformed image descriptor.
        Image(gcip::Error)=>"GCIP image descriptor {:?}",
        /// Overlapping authority or address space.
        Overlap=>"GCIP address conflict",
        /// Too many mappings for the supplied storage.
        Capacity=>"GCIP translation capacity",
        /// The operation would violate the active lease.
        State=>"GCIP resource phase",
        /// Invalid nonzero clock rate.
        Rate=>"GCIP operating rate",
        /// A firmware copy exceeds a CPU-visible allocation.
        Buffer=>"GCIP memory window",
    }
    /// Platform-reported failures.
    pub enum Fault{
        /// A power, translation or clock operation failed.
        Provider(hw::Kind)=>"GCIP resource provider {:?}",
    }
}
pub(crate) fn failed(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Provider(k).into(),
    }
}
