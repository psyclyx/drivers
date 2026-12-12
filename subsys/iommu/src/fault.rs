//! A translation fault as plain data (what Linux `report_iommu_fault()`
//! passes on: the device, the IOVA, read or write), plus a coarse reason.
//!
//! Each driver keeps its full record (an SMMU event, a VT-d fault
//! recording register, each with Linux's printed line) and converts it
//! with `From`; this is what an embedder that serves several IOMMU kinds
//! acts on.

/// Read or write (`IOMMU_FAULT_READ`/`IOMMU_FAULT_WRITE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Access {
    /// A DMA read.
    Read,
    /// A DMA write.
    Write,
}

/// Why the IOMMU refused the access, coarsely.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Reason {
    /// Nothing is mapped there, or the address is beyond the domain.
    Unmapped,
    /// A mapping exists but does not allow this access. VT-d has no
    /// present bit and reports an absent mapping this way too ("PTE Read
    /// access is not set").
    Permission,
    /// The device's configuration is missing or malformed (no STE or
    /// context entry, an invalid one, a disabled stream).
    Config,
    /// Fetching a table or configuration structure aborted.
    Fetch,
    /// Anything else; the driver's record has the detail.
    Other,
}

/// One translation fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fault {
    /// The requester as the IOMMU names it (StreamID, VT-d source id).
    pub device: u32,
    /// The faulting I/O virtual address (page granular on VT-d).
    pub iova: u64,
    /// Read or write.
    pub access: Access,
    /// Why.
    pub reason: Reason,
    /// The PASID / SubstreamID the request carried, if any.
    pub pasid: Option<u32>,
    /// The driver's own fault code (SMMU event id, VT-d fault reason).
    pub code: u8,
}
