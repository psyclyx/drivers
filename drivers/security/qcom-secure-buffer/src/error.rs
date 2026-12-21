//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Ownership transition already active or unavailable.
        State => "Ownership transition already active or unavailable",
        /// Invalid page or batch limits.
        Config => "Invalid page or batch limits",
        /// Empty, unaligned, overlapping or malformed physical sections.
        Sections => "Empty, unaligned, overlapping or malformed physical sections",
        /// Descriptor buffer is too small, unaligned or overlaps a section.
        Scratch => "Descriptor buffer is too small, unaligned or overlaps a section",
        /// Unknown VM, duplicate VM or invalid permissions.
        Access => "Unknown VM, duplicate VM or invalid permissions",
    }
    /// Device faults.
    pub enum Fault {
        /// Monitor transport failed.
        Transport(hw::Kind) => "Monitor transport {:?}",
        /// Ownership request failed.
        Service(u64) => "Assignment status {:#x}",
    }
}

pub(crate) const STATE: Error = Error::Invalid(Invalid::State);
pub(crate) const SECTIONS: Error = Error::Invalid(Invalid::Sections);
pub(crate) const SCRATCH: Error = Error::Invalid(Invalid::Scratch);
pub(crate) fn from_scm(e: scm::Error) -> Error {
    match e {
        scm::Error::Gone => Error::Gone,
        scm::Error::Device(scm::Fault::Transport(k)) => Error::Device(Fault::Transport(k)),
        scm::Error::Device(scm::Fault::Service(n)) => Error::Device(Fault::Service(n)),
        scm::Error::Invalid(scm::Invalid::Owners) => Error::Invalid(Invalid::Access),
        scm::Error::Invalid(scm::Invalid::Scratch) => SCRATCH,
        _ => SECTIONS,
    }
}
