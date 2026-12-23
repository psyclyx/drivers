//! What a driver may not do.

/// A hazard the driver ran into. The model records it and carries on with
/// what the chip would do, so the consequence shows as well.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Violation {
    /// Register access while the rails are off. Hangs the bus.
    AccessWhileOff(usize),
    /// Access to an offset with no register this chip documents.
    UnknownRegister(usize),
    /// A reset with `RESET_COMPLETED` masked.
    ResetIrqMasked,
    /// L2 powered on without the board's slice hash.
    L2Hash,
    /// `GPU_L2_CONFIG` or `GPU_ASN_HASH` changed while L2 was not off.
    L2ConfigWhileOn,
    /// L2 powered on with a coherency protocol the system does not have.
    CoherencyProtocol,
    /// L2 powered off with dirty lines in the GPU's caches: `lines` of them
    /// are lost, the first at `pa`.
    LostWrites {
        /// Physical address of the first line.
        pa: u64,
        /// How many.
        lines: usize,
    },
    /// L2 powered off while the MCU was running.
    L2OffWhileMcuRuns,
    /// The MCU disabled with L2 still powered (TITANHW_2922).
    McuDisabledBeforeL2Off,
    /// The host switched shader or tiler power, which is the MCU's.
    HostCorePower,
    /// A flush command with L2 off.
    FlushWhileL2Off,
    /// A flush command before the previous one finished.
    OverlappingFlush,
    /// A flush command with `CLEAN_CACHES_COMPLETED` of the previous one
    /// still pending.
    StaleFlushCompletion,

    /// The GPU read memory whose latest contents are in the CPU's cache.
    Unclean(u64),
    /// The page table walker did.
    UncleanPageTable(u64),
    /// The GPU read a cached line older than memory.
    StaleLine(u64),
    /// A dirty line of the GPU was written over newer contents.
    WritebackOverCpu(u64),
    /// Uncached access to a line that is in a cache and differs.
    MixedCacheability(u64),
    /// The test took back memory with dirty lines in the GPU's caches.
    FreedBeforeFlush(u64),
    /// The test took back memory that a live address space still reaches.
    FreedWhileMapped {
        /// Address space slot.
        slot: u8,
        /// Physical address.
        pa: u64,
    },

    /// An address space command with L2 off.
    MmuWhileL2Off(u8),
    /// An address space command before the last one finished.
    AsCommandWhileBusy(u8),
    /// `FLUSH_MEM` (GPU2019_3901).
    FlushMem(u8),
    /// `LOCK` or `UNLOCK` with an impossible `AS_LOCKADDR`: under 32 KiB,
    /// over 2^48 or with skip levels.
    LockRegion {
        /// Address space slot.
        slot: u8,
        /// The register.
        lockaddr: u64,
    },
    /// `LOCK` with a region locked.
    NestedLock(u8),
    /// The lock released through a region that does not cover it.
    UnlockElsewhere(u8),
    /// `UPDATE` with a region locked.
    UpdateWhileLocked(u8),
    /// A lock released while `SHADER_PWRTRANS` was set.
    UnlockDuringCoreTransition(u8),
    /// An address space command between a change of `GLB_ALLOC_EN` and its
    /// acknowledgement.
    MmuDuringCoreMaskChange(u8),
    /// An access used a translation that differs from the page tables.
    /// They were edited without a lock, or released without invalidating.
    StaleTranslation {
        /// Address space slot.
        slot: u8,
        /// Page.
        va: u64,
    },
    /// `AS_TRANSCFG` with a mode this driver cannot want.
    Transcfg(u8),
    /// A write-back `AS_MEMATTR` entry that claims CPU coherency.
    CoherentMemattr {
        /// Address space slot.
        slot: u8,
        /// Attribute index.
        index: u8,
    },
    /// A block mapping. The vendor allows 4 KiB pages only on this chip.
    BlockMapping {
        /// Address space slot.
        slot: u8,
        /// Address used.
        va: u64,
    },
    /// PBHA bits of a partition that is not allocated, or in a table entry.
    StalePbha {
        /// Address space slot.
        slot: u8,
        /// Address used.
        va: u64,
        /// The bits.
        pbha: u8,
    },
    /// The slot of a group on a CSG slot given to another page table.
    AsReusedOnSlot(u8),
    /// Slot 0 changed while the MCU was running.
    As0WhileMcuRuns,

    /// `MCU_CONTROL` set with L2 off.
    McuStartWithoutL2,
    /// `MCU_CONTROL` set with address space 0 unmapped.
    McuStartWithoutAs0,
    /// A firmware section the MCU found wrong when it booted.
    FirmwareSection {
        /// First wrong MCU address.
        va: u32,
        /// How it is wrong.
        why: SectionFault,
    },
    /// Woken from sleep while `AS_ACTIVE_INT` of slot 0 was set
    /// (TURSEHW_2716).
    WakeWhileAsActive,
    /// Halted with groups on CSG slots.
    HaltWithGroups(u32),
    /// A timer whose value makes no sense in the unit its configuration
    /// word selects.
    TimerUnit(Timer),
    /// A power-off timer of zero, which hands core power to the host.
    ZeroPoweroffTimer,
    /// `GLB_IDLE_TIMER` changed while `IDLE_ENABLE` was set: not seen.
    IdleTimerWhileEnabled,

    /// A group started before the global interface was configured.
    StartBeforeGlobalInit(u8),
    /// A state request that is not legal in the slot's present state.
    GroupState {
        /// CSG slot.
        group: u8,
        /// Acknowledged state.
        from: u32,
        /// Requested state.
        to: u32,
    },
    /// Two groups on slots with one priority.
    DuplicatePriority {
        /// CSG slot.
        group: u8,
        /// The other one.
        other: u8,
    },
    /// A group started on slot 0 or on an unmapped address space.
    GroupWithoutAs(u8),
    /// More than one tiler endpoint.
    TilerEndpoints(u8),
    /// A suspend buffer that is missing or not writable by the MCU.
    SuspendBuffer(u8),
    /// A suspend buffer reused before the state in it was flushed.
    SuspendBufferReuse(u8),
    /// `RESUME` from a buffer without a saved state in memory.
    ResumeState(u8),
    /// Bad ring address, ring size or queue pages.
    QueueConfig {
        /// CSG slot.
        group: u8,
        /// CS slot.
        queue: u8,
    },
    /// `CS_EXTRACT_INIT` that replays or skips instructions.
    ExtractInit {
        /// CSG slot.
        group: u8,
        /// CS slot.
        queue: u8,
    },
    /// `CS_INSERT` that went backwards or past the free space.
    Insert {
        /// CSG slot.
        group: u8,
        /// CS slot.
        queue: u8,
    },
    /// `TILER_OOM` acknowledged with the previous answer still in place.
    StaleHeapChunk {
        /// CSG slot.
        group: u8,
        /// CS slot.
        queue: u8,
    },
    /// A shader core or the tiler wrote through a cached entry that is not
    /// shareable: the other cores need not see it.
    /// linux: the end of `mair_to_memattr()`
    NotShareable {
        /// Address space slot.
        slot: u8,
        /// Page.
        va: u64,
    },
    /// A sync object mapped cached: its value stays in the GPU.
    CachedSyncObject(u64),
}

/// How a firmware section was wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionFault {
    /// No translation.
    Unmapped,
    /// The CPU's cache holds newer contents.
    Unclean,
    /// Not the image's bytes.
    Content,
    /// Cached where the image asks for uncached.
    Cacheability,
    /// Not writable or not executable.
    Permission,
}

/// Global timers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timer {
    /// `GLB_PWROFF_TIMER`.
    Poweroff,
    /// `GLB_IDLE_TIMER`.
    Idle,
    /// `GLB_EVICTION_TIMER`.
    Eviction,
    /// `GLB_PROGRESS_TIMER`.
    Progress,
}
