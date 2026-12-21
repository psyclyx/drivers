//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// MIU drain.
        Idle => "MIU drain",
    }
    /// Request errors.
    pub enum Invalid {
        /// Invalid bridge state.
        State => "Invalid bridge state",
        /// Unaligned or overlapping DWC3 apertures.
        Port => "Unaligned or overlapping DWC3 apertures",
        /// Invalid ETR peer segment.
        Sink => "Invalid ETR peer segment",
        /// Expected a non-control USB endpoint number.
        Endpoint => "Expected a non-control USB endpoint number",
        /// Short descriptor buffer.
        Output => "Short descriptor buffer",
        /// Invalid interface or alternate setting.
        Alternate => "Invalid interface or alternate setting",
        /// Invalid poll interval or excessive drain pulse count.
        Pace => "Invalid poll interval or excessive drain pulse count",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Bulk endpoints require full speed or faster.
        LowSpeed => "Bulk endpoints require full speed or faster",
    }
    /// Device faults.
    pub enum Fault {
        /// MIU still busy after all requested pulses.
        Pulses => "drain pulse budget exhausted",
        /// Provider rejected a resource request.
        Resource{target:crate::Resource,enable:bool} => "MIU provider {target:?} enable={enable} failed",
    }
}
