//! Everything that can go wrong, as data.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout` (a
//! [`Wait`] that elapsed: Linux `IOMMU_WAIT_OP` panics "DMAR hardware is
//! malfunctioning" instead), `Gone` (a status register read all ones),
//! `Invalid` (an argument the driver rejected), `Unsupported` (a
//! capability the unit lacks) and `Device` (a [`Fault`] the unit
//! reported).

use hw::RingError;

use crate::wire::dmar::DmarError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `GSTS.RTPS` after `GCMD.SRTP` (`iommu_set_root_entry()`).
        RootTablePointer => "GSTS.RTPS to set (root table pointer)",
        /// `GSTS.TES` after setting `GCMD.TE` (`iommu_enable_translation()`).
        TranslationEnable => "GSTS.TES to set (translation enable)",
        /// `GSTS.TES` to clear (`iommu_disable_translation()`).
        TranslationDisable => "GSTS.TES to clear (translation disable)",
        /// `GSTS.WBFS` to clear after `GCMD.WBF` (`iommu_flush_write_buffer()`).
        WriteBufferFlush => "GSTS.WBFS to clear (write buffer flush)",
        /// `GSTS.QIES` after setting `GCMD.QIE` (`__dmar_enable_qi()`).
        QueueEnable => "GSTS.QIES to set (queued invalidation enable)",
        /// `GSTS.QIES` to clear (`dmar_disable_qi()`).
        QueueDisable => "GSTS.QIES to clear (queued invalidation disable)",
        /// `IQH` to reach `IQT` before disabling the queue (`dmar_disable_qi()`,
        /// which gives up silently).
        QueueDrain => "IQH to reach IQT (queue drain)",
        /// `CCMD.ICC` to clear (`__iommu_flush_context()`).
        ContextInvalidation => "CCMD.ICC to clear (context-cache invalidation)",
        /// `IOTLB.IVT` to clear (`__iommu_flush_iotlb()`).
        IotlbInvalidation => "IOTLB.IVT to clear (IOTLB invalidation)",
        /// `PMEN.PRS` to clear (`iommu_disable_protect_mem_regions()`).
        ProtectedMemory => "PMEN.PRS to clear (protected memory disable)",
        /// An invalidation wait descriptor's status write (`qi_submit_sync()`).
        InvalidationWait { seq: u32 } => "invalidation wait descriptor {seq} to complete",
        /// Room on the invalidation queue (`qi_submit_sync()`'s `free_cnt` loop).
        QueueSpace => "room on the invalidation queue",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the spec requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A domain id the unit cannot hold, or one Linux reserves (0 under
        /// caching mode, 1 for pass-through).
        DomainId { did: u16, max: u32 } => "domain id {did} unusable (unit has {max})",
        /// An address or length that is not a multiple of 4 KiB.
        Unaligned { addr: u64 } => "{addr:#x} is not 4 KiB aligned",
        /// A zero-length map or unmap.
        EmptyRange => "empty address range",
        /// A mapping with neither read nor write permission.
        NoPermission => "mapping grants neither read nor write",
        /// An IOVA range beyond the domain's address width.
        IovaRange { end: u64, width: u8 } => "IOVA range ends at {end:#x}, beyond the {width}-bit domain",
        /// A physical address beyond what a page-table entry can hold.
        PhysicalRange { end: u64 } => "physical range ends at {end:#x}, beyond 52 bits",
        /// The IOVA is already mapped (Linux `-EADDRINUSE`).
        AlreadyMapped { iova: u64 } => "IOVA {iova:#x} is already mapped",
        /// Nothing is mapped at the IOVA.
        NotMapped { iova: u64 } => "IOVA {iova:#x} is not mapped",
        /// An unmap covering part of a large page.
        SplitLargePage { iova: u64, size: u64 } => "unmap at {iova:#x} would split a {size:#x}-byte page",
        /// The domain's page-table pool cannot hold the tables a map needs.
        OutOfTablePages { need: u32, free: u32 } => "map needs {need} page-table pages, {free} free",
        /// The root table's pool has no context table left for another bus.
        OutOfContextTables { bus: u8 } => "no context table left for bus {bus:#04x}",
        /// The source id already has a present context entry; detach first.
        Attached { sid: u16 } => "source id {sid:#06x} is already attached",
        /// A page-table pointer outside the domain's page pool: the table
        /// memory was changed behind the driver's back.
        TablePointer { addr: u64 } => "page-table pointer {addr:#x} outside the domain's pool",
        /// A context entry that is not present was passed to attach.
        NotPresent => "context entry is not present",
        /// A queue state whose indices no queue of its size can be in.
        QueueState => "queue state indices out of range",
        /// The operation needs another lifecycle state.
        State { state: crate::ctrl::State } => "operation not allowed while {state:?}",
        /// A flush owing a write-buffer flush was given to the queue alone:
        /// `GCMD.WBF` has no descriptor (apply it with
        /// `Controller::invalidate_queued` or `subsys::Queued`).
        WriteBufferFlush => "a write-buffer flush is a register operation, not a queued one",
        /// The ACPI DMAR table did not parse.
        Dmar(DmarError) => "DMAR table: {}",
    }

    /// Capabilities the unit lacks.
    pub enum Unsupported {
        /// `CAP.SAGAW` offers no page-table depth this driver walks
        /// (Linux `iommu_calculate_agaw()` < 0: "Cannot get a valid agaw").
        AddressWidth { sagaw: u8 } => "no supported adjusted guest address width (SAGAW {sagaw:#x})",
        /// `ECAP.QI` is clear: no queued invalidation (Linux falls back to
        /// register-based invalidation).
        QueuedInvalidation => "queued invalidation not supported",
        /// `ECAP.PT` is clear: no pass-through context entries.
        PassThrough => "pass-through translation not supported",
        /// The unit's architecture version is below 1.0.
        Version { major: u8, minor: u8 } => "VT-d version {major}.{minor} unsupported",
    }

    /// What the unit reported.
    pub enum Fault {
        /// `FSTS.IQE`: the unit could not process a descriptor of this
        /// submission (`qi_check_fault()`). The queue was drained past it.
        QueueError { iqei: u8, head: u32 } => "invalidation queue error {iqei:#x} at descriptor {head}",
        /// `FSTS.ITE`: a device-TLB invalidation timed out; pending waits
        /// were aborted.
        InvalidationTimeout { sid: u16 } => "device-TLB invalidation time-out (source id {sid:#06x})",
        /// The invalidation queue has no room and the unit is not consuming it.
        QueueFull => "invalidation queue full",
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

impl From<DmarError> for Error {
    fn from(e: DmarError) -> Self {
        Invalid::Dmar(e).into()
    }
}
