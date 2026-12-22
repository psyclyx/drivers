//! Register map of a CSF Mali GPU, architecture 11.
//!
//! linux: panthor_gpu_regs.h, panthor_mmu_regs.h, panthor_fw_regs.h. A
//! register or field upstream does not name uses kbase's name
//! (mali_kbase_regmap_csf.c, mali_kbase_regmap_csf_macros.h,
//! mali_kbase_hw_access_regmap.h). Every 64-bit register is a low and a
//! high 32-bit word.
//!
//! Rows without `unordered` tell the GPU to look at memory the CPU wrote:
//! doorbells, `AS_COMMAND` (page tables) and `MCU_CONTROL` (firmware).

/// Bytes of the register window on Zuma Pro, 64 doorbell pages included.
pub const WINDOW: usize = 0x48_0000;
/// Offset between two address space slots.
pub const MMU_AS_STRIDE: usize = 0x40;
/// Address space slots the register map has room for.
pub const MMU_AS_COUNT: usize = 16;
/// Offset between two doorbell pages.
pub const CSF_DOORBELL_STRIDE: usize = 0x1_0000;
/// Doorbell pages in [`WINDOW`].
pub const CSF_NUM_DOORBELL: usize = 64;
/// The kernel's doorbell. All others belong to one queue group each.
pub const CSF_GLB_DOORBELL_ID: usize = 0;

hw::bitfield! {
    /// `GPU_ID`.
    pub struct GpuId(u32) {
        /// Status of the release.
        VER_STATUS: [0..4],
        /// pM.
        VER_MINOR: [4..12],
        /// rN.
        VER_MAJOR: [12..16],
        /// 2 for tTUx.
        PROD_MAJOR: [16..20],
        /// Architecture revision.
        ARCH_REV: [20..24],
        /// Architecture minor.
        ARCH_MINOR: [24..28],
        /// 11 here.
        ARCH_MAJOR: [28..32],
    }
}

hw::bitfield! {
    /// `GPU_L2_FEATURES`.
    pub struct L2Features(u32) {
        /// log2 of the line size in bytes.
        LINE_SIZE: [0..8],
        /// log2 of the size of one slice.
        CACHE_SIZE: [16..24],
    }
}

hw::bitfield! {
    /// `GPU_MEM_FEATURES`.
    pub struct MemFeatures(u32) {
        /// Cores within one group are coherent through L2.
        COHERENT_CORE_GROUP: [0],
        /// Core groups are coherent with each other.
        COHERENT_SUPER_GROUP: [1],
        /// L2 slices minus one.
        L2_SLICES: [8..12],
    }
}

hw::bitfield! {
    /// `GPU_MMU_FEATURES`.
    pub struct MmuFeatures(u32) {
        /// Virtual address bits.
        VA_BITS: [0..8],
        /// Physical address bits.
        PA_BITS: [8..16],
    }
}

hw::bitfield! {
    /// The four registers of the GPU interrupt block.
    pub struct GpuIrq(u32) {
        /// Bus or cache fault, see `GPU_FAULT_STATUS`.
        FAULT: [0],
        /// Fault in protected mode.
        PROTM_FAULT: [1],
        /// A reset finished.
        RESET_COMPLETED: [8],
        /// One core finished a power transition.
        POWER_CHANGED: [9],
        /// Every core finished its transition.
        POWER_CHANGED_ALL: [10],
        /// A flush command finished.
        CLEAN_CACHES_COMPLETED: [17],
        /// A doorbell rang while the MCU had doorbells masked.
        DOORBELL_MIRROR: [18],
        /// The MCU halted or died.
        MCU_STATUS_CHANGED: [19],
    }
}

hw::bitfield! {
    /// The four registers of the job interrupt block.
    pub struct JobIrq(u32) {
        /// One bit per queue group slot.
        CSG_IF: [0..31],
        /// The global interface has news. The first one after a firmware
        /// load means the boot is complete.
        GLOBAL_IF: [31],
    }
}

hw::bitfield! {
    /// The four registers of the MMU interrupt block, a bit per slot.
    pub struct MmuIrq(u32) {
        /// Page fault.
        PAGE_FAULT: [0..16],
        /// kbase: bus error. panthor: request complete. Both mask it.
        BUS_ERROR: [16..32],
    }
}

hw::bitfield! {
    /// `GPU_CMD`: an opcode and its payload. Whole commands are in
    /// [`command`].
    pub struct GpuCmd(u32) {
        /// Operation.
        CODE: [0..8],
        /// Its argument.
        PAYLOAD: [8..32],
    }
}

/// Values of `GPU_CMD`.
pub mod command {
    use super::GpuCmd;

    /// `GPU_CMD_DEF`.
    #[must_use]
    pub const fn define(code: u32, payload: u32) -> GpuCmd {
        GpuCmd(code | payload << 8)
    }
    /// Write dirty lines to memory.
    pub const CACHE_CLEAN: u32 = 1 << 0;
    /// Drop lines.
    pub const CACHE_INV: u32 = 1 << 1;
    /// `GPU_FLUSH_CACHES`: what to do to L2, to the shader cores'
    /// load-store caches, and to the read-only rest, each a set of
    /// [`CACHE_CLEAN`] and [`CACHE_INV`].
    #[must_use]
    pub const fn flush_caches(l2: u32, lsc: u32, other: u32) -> GpuCmd {
        define(4, l2 | lsc << 4 | other << 8)
    }

    /// Do nothing.
    pub const NOP: GpuCmd = define(0, 0);
    /// Finish bus traffic, then reset.
    pub const SOFT_RESET: GpuCmd = define(1, 1);
    /// Reset at once.
    pub const HARD_RESET: GpuCmd = define(1, 2);
    /// Release the cycle counter.
    pub const CYCLE_COUNT_STOP: GpuCmd = define(3, 0);
    /// Keep the cycle counter running.
    pub const CYCLE_COUNT_START: GpuCmd = define(3, 1);
    /// Enter protected mode.
    pub const SET_PROTECTED_MODE: GpuCmd = define(5, 0);
    /// Clear the fault status and address registers.
    pub const CLEAR_FAULT: GpuCmd = define(7, 0);
    /// Write back L2 and LSC, keeping their lines.
    pub const CACHE_CLN_L2_LSC: GpuCmd = flush_caches(CACHE_CLEAN, CACHE_CLEAN, 0);
    /// Write back and drop L2.
    pub const CACHE_CLN_INV_L2: GpuCmd = flush_caches(CACHE_CLEAN | CACHE_INV, 0, 0);
    /// Write back and drop L2 and LSC.
    pub const CACHE_CLN_INV_L2_LSC: GpuCmd =
        flush_caches(CACHE_CLEAN | CACHE_INV, CACHE_CLEAN | CACHE_INV, 0);
    /// Write back and drop LSC.
    pub const CACHE_CLN_INV_LSC: GpuCmd = flush_caches(0, CACHE_CLEAN | CACHE_INV, 0);
    /// Write back and drop everything.
    pub const CACHE_CLN_INV_FULL: GpuCmd =
        flush_caches(CACHE_CLEAN | CACHE_INV, CACHE_CLEAN | CACHE_INV, CACHE_INV);
}

hw::bitfield! {
    /// `GPU_STATUS`.
    pub struct GpuStatus(u32) {
        /// Work is running.
        ACTIVE: [0],
        /// A power transition is running.
        PWR_ACTIVE: [1],
        /// A page fault is being handled.
        PAGE_FAULT: [4],
        /// Protected mode is on.
        PROTM_ACTIVE: [7],
        /// Debug is permitted by the fuses.
        DBG_ENABLED: [8],
    }
}

hw::bitfield! {
    /// `GPU_FAULT_STATUS`.
    pub struct GpuFaultStatus(u32) {
        /// One of [`exception`].
        EXCEPTION_TYPE: [0..8],
        /// One of [`access_type`].
        ACCESS_TYPE: [8..10],
        /// `GPU_FAULT_ADDR` holds the address.
        ADDRESS_VALID: [10],
        /// `JASID` is known.
        JASID_VALID: [11],
        /// Address space slot of the access.
        JASID: [12..16],
        /// Requesting unit.
        SOURCE_ID: [16..32],
    }
}

/// Access types of both fault status registers.
pub mod access_type {
    /// Atomic.
    pub const ATOMIC: u32 = 0;
    /// Instruction fetch.
    pub const EXECUTE: u32 = 1;
    /// Load.
    pub const READ: u32 = 2;
    /// Store.
    pub const WRITE: u32 = 3;
}

/// Exception types, one code space for the GPU and MMU fault registers and
/// the firmware's `CS_FAULT` and `CS_FATAL`.
///
/// linux: enum drm_panthor_exception_type (panthor_device.h)
pub mod exception {
    /// Nothing happened.
    pub const OK: u8 = 0x00;
    /// Terminated by a request.
    pub const TERMINATED: u8 = 0x04;
    /// Raised by the user's own instruction.
    pub const KABOOM: u8 = 0x05;
    /// Raised by the user's own instruction.
    pub const EUREKA: u8 = 0x06;
    /// Still running.
    pub const ACTIVE: u8 = 0x08;
    /// Resources taken away.
    pub const CS_RES_TERM: u8 = 0x0f;
    /// Codes up to this one are not faults.
    pub const MAX_NON_FAULT: u8 = 0x3f;
    /// Queue set up wrongly.
    pub const CS_CONFIG_FAULT: u8 = 0x40;
    /// Only a GPU reset helps.
    pub const CS_UNRECOVERABLE: u8 = 0x41;
    /// Work needs an endpoint the group may not use.
    pub const CS_ENDPOINT_FAULT: u8 = 0x44;
    /// The command stream touched memory it cannot reach.
    pub const CS_BUS_FAULT: u8 = 0x48;
    /// Unknown instruction in the command stream.
    pub const CS_INSTR_INVALID: u8 = 0x49;
    /// Calls nested too deeply.
    pub const CS_CALL_STACK_OVERFLOW: u8 = 0x4a;
    /// Waited on a sync object that carries an error.
    pub const CS_INHERIT_FAULT: u8 = 0x4b;
    /// Shader jumped outside its code.
    pub const INSTR_INVALID_PC: u8 = 0x50;
    /// Unknown shader instruction.
    pub const INSTR_INVALID_ENC: u8 = 0x51;
    /// Shader barrier misuse.
    pub const INSTR_BARRIER_FAULT: u8 = 0x55;
    /// Ray traversal stack overflow. kbase only.
    pub const RT_STACK_OVERFLOW: u8 = 0x56;
    /// Bad descriptor or data.
    pub const DATA_INVALID_FAULT: u8 = 0x58;
    /// Tile outside the framebuffer.
    pub const TILE_RANGE_FAULT: u8 = 0x59;
    /// Address outside the permitted range.
    pub const ADDR_RANGE_FAULT: u8 = 0x5a;
    /// Reported late.
    pub const IMPRECISE_FAULT: u8 = 0x5b;
    /// Out of memory.
    pub const OOM: u8 = 0x60;
    /// The firmware failed.
    pub const CSF_FW_INTERNAL_ERROR: u8 = 0x68;
    /// Another group did not release resources in time.
    pub const CSF_RES_EVICTION_TIMEOUT: u8 = 0x69;
    /// Memory bus error.
    pub const GPU_BUS_FAULT: u8 = 0x80;
    /// Conflicting shareability inside the GPU.
    pub const GPU_SHAREABILITY_FAULT: u8 = 0x88;
    /// Conflicting shareability with the system.
    pub const SYS_SHAREABILITY_FAULT: u8 = 0x89;
    /// Conflicting cacheability inside the GPU.
    pub const GPU_CACHEABILITY_FAULT: u8 = 0x8a;
    /// No translation, plus the level 0..=4.
    pub const TRANSLATION_FAULT_0: u8 = 0xc0;
    /// Not permitted, plus the level 0..=3.
    pub const PERM_FAULT_0: u8 = 0xc8;
    /// Access flag clear, plus the level minus one, for levels 1..=3.
    pub const ACCESS_FLAG_1: u8 = 0xd9;
    /// Virtual address too large.
    pub const ADDR_SIZE_FAULT_IN: u8 = 0xe0;
    /// Physical address too large, plus the level 0..=3.
    pub const ADDR_SIZE_FAULT_OUT0: u8 = 0xe4;
    /// Unusable memory attribute, plus the level 0..=3.
    pub const MEM_ATTR_FAULT_0: u8 = 0xe8;
}

hw::bitfield! {
    /// `GPU_L2_CONFIG`.
    pub struct L2Config(u32) {
        /// Limit the usable size.
        SIZE: [16..24],
        /// Select slices with `GPU_ASN_HASH` instead of the built-in hash.
        ASN_HASH_ENABLE: [24],
    }
}

/// Written to `GPU_PWR_KEY` to unlock the override registers.
pub const GPU_PWR_KEY_UNLOCK: u32 = 0x2968_A819;

hw::bitfield! {
    /// `GPU_FEATURES`.
    pub struct GpuFeatures(u64) {
        /// Ray intersection unit.
        RAY_INTERSECTION: [2],
        /// Sync objects across streams.
        CROSS_STREAM_SYNC: [3],
        /// Neural engine.
        NEURAL_ENGINE: [4],
        /// Ray traversal unit.
        RAY_TRAVERSAL: [5],
    }
}

/// `GPU_COHERENCY_PROTOCOL` values.
pub mod coherency {
    /// ACE-Lite.
    pub const ACE_LITE: u32 = 0;
    /// Full ACE.
    pub const ACE: u32 = 1;
    /// Not coherent with the CPU.
    pub const NONE: u32 = 31;
}

hw::bitfield! {
    /// `L2_MMU_CONFIG`. The limits are fractions, zero for none, in the
    /// default encoding kbase applies to this chip (kbase_set_mmu_quirks).
    pub struct L2MmuConfig(u32) {
        /// Snooping may differ from the page's shareability.
        ALLOW_SNOOP_DISPARITY: [23],
        /// External read limit.
        LIMIT_EXTERNAL_READS: [24..26],
        /// External write limit.
        LIMIT_EXTERNAL_WRITES: [26..28],
    }
}

hw::bitfield! {
    /// `MCU_CONTROL`.
    pub struct McuControl(u32) {
        /// One of [`McuControl::DISABLE`], [`McuControl::ENABLE`],
        /// [`McuControl::AUTO`].
        REQ: [0..2],
        /// Doorbells do not reach the MCU. Set while it sleeps.
        DOORBELL_DISABLE: [31],
    }
}
impl McuControl {
    /// Stop the MCU.
    pub const DISABLE: u32 = 0;
    /// Start it.
    pub const ENABLE: u32 = 1;
    /// Start it, and again after a protected mode reset.
    pub const AUTO: u32 = 2;
}

hw::bitfield! {
    /// `MCU_STATUS`.
    pub struct McuStatus(u32) {
        /// One of the constants of this type.
        VALUE: [0..2],
    }
}
impl McuStatus {
    /// Not running.
    pub const DISABLED: u32 = 0;
    /// Running.
    pub const ENABLED: u32 = 1;
    /// Halted or asleep.
    pub const HALT: u32 = 2;
    /// Died.
    pub const FATAL: u32 = 3;
}

hw::regs! {
    /// GPU control: identity, faults, core power, caches and the MCU switch.
    pub map GPU_CONTROL {
        /// Product, architecture and revision.
        GPU_ID: GpuId = 0x000, unordered;
        /// L2 geometry.
        GPU_L2_FEATURES: L2Features = 0x004, unordered;
        /// Shader core variant.
        GPU_CORE_FEATURES: u32 = 0x008, unordered;
        /// Tiler geometry.
        GPU_TILER_FEATURES: u32 = 0x00c, unordered;
        /// Coherency between cores, and L2 slice count.
        GPU_MEM_FEATURES: MemFeatures = 0x010, unordered;
        /// Address widths.
        GPU_MMU_FEATURES: MmuFeatures = 0x014, unordered;
        /// Bit per address space slot.
        GPU_AS_PRESENT: u32 = 0x018, unordered;
        /// Command stream frontend version.
        GPU_CSF_ID: u32 = 0x01c, unordered;
        /// Pending, masked or not. Writing sets bits.
        GPU_IRQ_RAWSTAT: GpuIrq = 0x020, unordered;
        /// Write one to clear.
        GPU_IRQ_CLEAR: GpuIrq = 0x024, unordered;
        /// One enables.
        GPU_IRQ_MASK: GpuIrq = 0x028, unordered;
        /// Pending and enabled.
        GPU_IRQ_STATUS: GpuIrq = 0x02c, unordered;
        /// Reset, flush, counters, faults.
        GPU_CMD: GpuCmd = 0x030, unordered;
        /// Activity.
        GPU_STATUS: GpuStatus = 0x034, unordered;
        /// Bus fault cause.
        GPU_FAULT_STATUS: GpuFaultStatus = 0x03c, unordered;
        /// Bus fault address.
        GPU_FAULT_ADDR: u64 = 0x040, unordered;
        /// L2 size and slice hash. Latched when L2 powers on.
        GPU_L2_CONFIG: L2Config = 0x048, unordered;
        /// Unlocks the overrides.
        GPU_PWR_KEY: u32 = 0x050, unordered;
        /// Power controller override 0.
        GPU_PWR_OVERRIDE0: u32 = 0x054, unordered;
        /// Power controller override 1.
        GPU_PWR_OVERRIDE1: u32 = 0x058, unordered;
        /// Optional units.
        GPU_FEATURES: GpuFeatures = 0x060, unordered;
        /// Performance counter block size.
        GPU_PRFCNT_FEATURES: u32 = 0x068, unordered;
        /// Added to the system timestamp.
        GPU_TIMESTAMP_OFFSET: u64 = 0x088, unordered;
        /// Core clock cycles, while enabled.
        GPU_CYCLE_COUNT: u64 = 0x090, unordered;
        /// System timestamp.
        GPU_TIMESTAMP: u64 = 0x098, unordered;
        /// Threads per core.
        GPU_THREAD_MAX_THREADS: u32 = 0x0a0, unordered;
        /// Threads per workgroup.
        GPU_THREAD_MAX_WORKGROUP_SIZE: u32 = 0x0a4, unordered;
        /// Threads per barrier.
        GPU_THREAD_MAX_BARRIER_SIZE: u32 = 0x0a8, unordered;
        /// Registers and task queue.
        GPU_THREAD_FEATURES: u32 = 0x0ac, unordered;
        /// Supported formats.
        GPU_TEXTURE_FEATURES: u32 = 0x0b0, array(4, 4), unordered;
        /// Doorbell count.
        GPU_DOORBELL_FEATURES: u32 = 0x0c0, unordered;
        /// Shader cores that exist.
        GPU_SHADER_PRESENT: u64 = 0x100, unordered;
        /// Tilers that exist.
        GPU_TILER_PRESENT: u64 = 0x110, unordered;
        /// L2 groups that exist.
        GPU_L2_PRESENT: u64 = 0x120, unordered;
        /// Shader cores powered.
        SHADER_READY: u64 = 0x140, unordered;
        /// Tilers powered.
        TILER_READY: u64 = 0x150, unordered;
        /// L2 powered.
        L2_READY: u64 = 0x160, unordered;
        /// Power on shader cores. The MCU's, while it owns the cores.
        SHADER_PWRON: u64 = 0x180, unordered;
        /// Power on tilers. The MCU's, while it owns the cores.
        TILER_PWRON: u64 = 0x190, unordered;
        /// Power on L2.
        L2_PWRON: u64 = 0x1a0, unordered;
        /// Power off shader cores.
        SHADER_PWROFF: u64 = 0x1c0, unordered;
        /// Power off tilers.
        TILER_PWROFF: u64 = 0x1d0, unordered;
        /// Power off L2.
        L2_PWROFF: u64 = 0x1e0, unordered;
        /// Shader cores in transition.
        SHADER_PWRTRANS: u64 = 0x200, unordered;
        /// Tilers in transition.
        TILER_PWRTRANS: u64 = 0x210, unordered;
        /// L2 in transition.
        L2_PWRTRANS: u64 = 0x220, unordered;
        /// Shader cores working.
        SHADER_PWRACTIVE: u64 = 0x240, unordered;
        /// Tilers working.
        TILER_PWRACTIVE: u64 = 0x250, unordered;
        /// L2 working.
        L2_PWRACTIVE: u64 = 0x260, unordered;
        /// Metal fix identification.
        GPU_REVID: u32 = 0x280, unordered;
        /// Slice hash, used if `ASN_HASH_ENABLE`. Latched with it.
        GPU_ASN_HASH: u32 = 0x2c0, array(3, 4), unordered;
        /// Bit per supported protocol.
        GPU_COHERENCY_FEATURES: u32 = 0x300, unordered;
        /// One of [`coherency`].
        GPU_COHERENCY_PROTOCOL: u32 = 0x304, unordered;
        /// PBHA override per transaction source.
        SYSC_PBHA_OVERRIDE: u32 = 0x320, array(4, 4), unordered;
        /// System cache allocation per transaction source.
        SYSC_ALLOC: u32 = 0x340, array(8, 4), unordered;
        /// Start and stop the firmware processor. The start reads memory.
        MCU_CONTROL: McuControl = 0x700;
        /// What it is doing.
        MCU_STATUS: McuStatus = 0x704, unordered;
        /// Core stacks that exist.
        STACK_PRESENT: u64 = 0xe00, unordered;
        /// Core stacks powered.
        STACK_READY: u64 = 0xe10, unordered;
        /// Power on core stacks.
        STACK_PWRON: u64 = 0xe20, unordered;
        /// Power off core stacks.
        STACK_PWROFF: u64 = 0xe30, unordered;
        /// Core stacks in transition.
        STACK_PWRTRANS: u64 = 0xe40, unordered;
        /// Frontend configuration.
        CSF_CONFIG: u32 = 0xf00, unordered;
        /// Shader core configuration.
        SHADER_CONFIG: u32 = 0xf04, unordered;
        /// Tiler configuration.
        TILER_CONFIG: u32 = 0xf08, unordered;
        /// Bus limits.
        L2_MMU_CONFIG: L2MmuConfig = 0xf0c, unordered;
        /// Debug control.
        GPU_DBG: u32 = 0xfe8, unordered;
    }
}

hw::regs! {
    /// Interrupts of the firmware interface.
    pub map JOB_CONTROL {
        /// Pending, masked or not.
        JOB_IRQ_RAWSTAT: JobIrq = 0x1000, unordered;
        /// Write one to clear.
        JOB_IRQ_CLEAR: JobIrq = 0x1004, unordered;
        /// One enables.
        JOB_IRQ_MASK: JobIrq = 0x1008, unordered;
        /// Pending and enabled.
        JOB_IRQ_STATUS: JobIrq = 0x100c, unordered;
    }
}

hw::bitfield! {
    /// `AS_LOCKADDR`. Encode with the region's base, a multiple of its size.
    pub struct AsLockaddr(u64) {
        /// log2 of the region size, minus one.
        SIZE: [0..6],
        /// Only from architecture 12.0.4. Zero here.
        FLUSH_SKIP_LEVELS: [6..10],
        /// Base in 4 KiB units.
        BASE: [12..64],
    }
}

/// log2 of the smallest region an `AS_LOCKADDR` may describe before
/// architecture 12 (`AS_LOCK_REGION_MIN_SIZE`).
pub const AS_LOCK_REGION_MIN_SIZE_LOG2: u32 = 15;

/// Values of `AS_COMMAND`.
pub mod as_command {
    /// Do nothing.
    pub const NOP: u32 = 0;
    /// Take over `TRANSTAB`, `MEMATTR` and `TRANSCFG`.
    pub const UPDATE: u32 = 1;
    /// Stall accesses to the region in `LOCKADDR`.
    pub const LOCK: u32 = 2;
    /// Invalidate the region's translations and release it.
    pub const UNLOCK: u32 = 3;
    /// Drop translations of the region, then release it.
    pub const FLUSH_PT: u32 = 4;
    /// As `FLUSH_PT`, plus a cache flush. Broken on this chip
    /// (GPU2019_3901): never use it.
    pub const FLUSH_MEM: u32 = 5;
}

hw::bitfield! {
    /// `AS_FAULTSTATUS`.
    pub struct AsFaultStatus(u32) {
        /// One of [`exception`].
        EXCEPTION_TYPE: [0..8],
        /// One of [`access_type`].
        ACCESS_TYPE: [8..10],
        /// Decoder fault rather than slave fault (panthor_mmu.c).
        DECODER_FAULT: [10],
        /// Requesting unit.
        SOURCE_ID: [16..32],
    }
}

hw::bitfield! {
    /// `AS_STATUS`.
    pub struct AsStatus(u32) {
        /// A command is running (`AS_ACTIVE_EXT`).
        AS_ACTIVE: [0],
        /// The slot is busy inside the GPU (TURSEHW_2716).
        AS_ACTIVE_INT: [1],
    }
}

hw::bitfield! {
    /// `AS_TRANSCFG`.
    pub struct AsTranscfg(u64) {
        /// One of [`adrmode`].
        ADRMODE: [0..4],
        /// 55 minus the virtual address width.
        INA_BITS: [6..11],
        /// Physical address width override.
        OUTA_BITS: [14..19],
        /// Concatenated start level.
        SL_CONCAT: [22],
        /// Table walks: 1 non-cacheable, 2 write-back.
        PTW_MEMATTR: [24..26],
        /// Table walks: 0 none, 2 outer, 3 inner shareable.
        PTW_SH: [28..30],
        /// Table walks allocate on read.
        PTW_RA: [30],
        /// Ignore permissions in table entries.
        DISABLE_HIER_AP: [33],
        /// Do not fault on a clear access flag.
        DISABLE_AF_FAULT: [34],
        /// Writable implies no-execute.
        WXN: [35],
        /// Executable implies readable.
        XREADABLE: [36],
    }
}
impl AsTranscfg {
    /// `PTW_MEMATTR`: non-cacheable.
    pub const PTW_MEMATTR_NC: u64 = 1;
    /// `PTW_MEMATTR`: write-back.
    pub const PTW_MEMATTR_WB: u64 = 2;
    /// `PTW_SH`: not shareable.
    pub const PTW_SH_NS: u64 = 0;
    /// `PTW_SH`: outer shareable.
    pub const PTW_SH_OS: u64 = 2;
    /// `PTW_SH`: inner shareable.
    pub const PTW_SH_IS: u64 = 3;
}

/// Values of `AsTranscfg::ADRMODE`.
pub mod adrmode {
    /// Every access faults.
    pub const UNMAPPED: u64 = 1;
    /// No translation.
    pub const IDENTITY: u64 = 2;
    /// Arm stage 1, 4 KiB granule.
    pub const AARCH64_4K: u64 = 6;
    /// Arm stage 1, 64 KiB granule.
    pub const AARCH64_64K: u64 = 8;
}

hw::bitfield! {
    /// One byte of `AS_MEMATTR`.
    pub struct MemAttr(u8) {
        /// With `ALLOC_EXPL`: allocate on write.
        ALLOC_W: [0],
        /// With `ALLOC_EXPL`: allocate on read.
        ALLOC_R: [1],
        /// [`MemAttr::ALLOC_IMPL`] or [`MemAttr::ALLOC_EXPL`].
        ALLOC_SEL: [2..4],
        /// Who is coherent.
        COHERENCY: [4..6],
        /// Shared, non-cacheable, write-back or fault.
        MEMORY_TYPE: [6..8],
    }
}
impl MemAttr {
    /// The implementation decides on allocation.
    pub const ALLOC_IMPL: u8 = 2;
    /// `ALLOC_W` and `ALLOC_R` decide.
    pub const ALLOC_EXPL: u8 = 3;
    /// Coherent within the GPU only.
    pub const SH_MIDGARD_INNER: u8 = 0;
    /// Coherent with the CPU, if the bus is.
    pub const SH_CPU_INNER: u8 = 1;
    /// The same, shader core caches included.
    pub const SH_CPU_INNER_SHADER_COH: u8 = 2;
    /// Shared with the CPU.
    pub const SHARED: u8 = 0;
    /// Not cached.
    pub const INNER_OUTER_NC: u8 = 1;
    /// Write-back.
    pub const INNER_OUTER_WB: u8 = 2;
    /// Accesses fault.
    pub const FAULT: u8 = 3;
}

hw::regs! {
    /// The GPU's MMU. The `AS_` rows are slot 0. Slot n is
    /// [`MMU_AS_STRIDE`] further on.
    pub map MMU_CONTROL {
        /// Pending, masked or not.
        MMU_IRQ_RAWSTAT: MmuIrq = 0x2000, unordered;
        /// Write one to clear.
        MMU_IRQ_CLEAR: MmuIrq = 0x2004, unordered;
        /// One enables.
        MMU_IRQ_MASK: MmuIrq = 0x2008, unordered;
        /// Pending and enabled.
        MMU_IRQ_STATUS: MmuIrq = 0x200c, unordered;
        /// Top-level table.
        AS_TRANSTAB: u64 = 0x2400, array(16, 0x40), unordered;
        /// Eight [`MemAttr`] bytes, selected by a page's attribute index.
        AS_MEMATTR: u64 = 0x2408, array(16, 0x40), unordered;
        /// Region of the next lock.
        AS_LOCKADDR: AsLockaddr = 0x2410, array(16, 0x40), unordered;
        /// One of [`as_command`]. The GPU reads page tables after it.
        AS_COMMAND: u32 = 0x2418, array(16, 0x40);
        /// Fault cause.
        AS_FAULTSTATUS: AsFaultStatus = 0x241c, array(16, 0x40), unordered;
        /// Fault address.
        AS_FAULTADDRESS: u64 = 0x2420, array(16, 0x40), unordered;
        /// Command progress.
        AS_STATUS: AsStatus = 0x2428, array(16, 0x40), unordered;
        /// Translation mode.
        AS_TRANSCFG: AsTranscfg = 0x2430, array(16, 0x40), unordered;
        /// Implementation-defined fault detail.
        AS_FAULTEXTRA: u64 = 0x2438, array(16, 0x40), unordered;
    }
}

hw::regs! {
    /// Flush counter and doorbells. Each lies on a page of its own, so
    /// that it can be mapped to user space.
    pub map CSF_USER {
        /// Identifies the latest cache flush. A `FLUSH_CACHE2` with an older
        /// number is skipped, zero never is.
        CSF_GPU_LATEST_FLUSH_ID: u32 = 0x1_0000, unordered;
        /// Write 1. Doorbell 0 is the kernel's.
        CSF_DOORBELL: u32 = 0x8_0000, array(64, 0x1_0000);
    }
}

hw::bitfield! {
    /// `IPA_CONTROL_STATUS`.
    pub struct IpaStatus(u32) {
        /// A command is running.
        COMMAND_ACTIVE: [0],
        /// A protected mode switch reset the counters.
        PROTECTED_MODE: [8],
        /// The counters were reset.
        RESET: [9],
        /// The sampling timer is enabled.
        TIMER_ENABLED: [31],
    }
}

/// Values of `IPA_CONTROL_COMMAND`.
///
/// kbase: COMMAND_* (mali_kbase_csf_ipa_control.c)
pub mod ipa_command {
    /// Take over the counter selection.
    pub const APPLY: u32 = 1;
    /// Copy counters to the value registers.
    pub const SAMPLE: u32 = 3;
    /// Acknowledge a protected mode reset.
    pub const PROTECTED_ACK: u32 = 4;
    /// Acknowledge a reset.
    pub const RESET_ACK: u32 = 5;
}

/// CSHW counter: cycles in which the frontend's iterators had work. The
/// utilisation counter to use on this chip.
pub const IPA_GPU_ITER_ACTIVE: u8 = 6;
/// CSHW counter: cycles in which the MCU ran.
pub const IPA_MCU_ACTIVE: u8 = 5;
/// CSHW counter kbase avoids on this chip: it counts wrongly.
pub const IPA_GPU_ACTIVE: u8 = 4;

hw::regs! {
    /// Utilisation counters. Upstream does not use them.
    pub map IPA_CONTROL {
        /// One of [`ipa_command`].
        IPA_CONTROL_COMMAND: u32 = 0x4_0000, unordered;
        /// Progress.
        IPA_CONTROL_STATUS: IpaStatus = 0x4_0004, unordered;
        /// Sampling interval.
        IPA_CONTROL_TIMER: u32 = 0x4_0008, unordered;
        /// Eight counter numbers, a byte each: frontend.
        IPA_CONTROL_SELECT_CSHW: u64 = 0x4_0010, unordered;
        /// Memory system.
        IPA_CONTROL_SELECT_MEMSYS: u64 = 0x4_0018, unordered;
        /// Tiler.
        IPA_CONTROL_SELECT_TILER: u64 = 0x4_0020, unordered;
        /// Shader cores.
        IPA_CONTROL_SELECT_SHADER: u64 = 0x4_0028, unordered;
        /// Frontend samples.
        IPA_CONTROL_VALUE_CSHW: u64 = 0x4_0100, array(8, 8), unordered;
        /// Memory system samples.
        IPA_CONTROL_VALUE_MEMSYS: u64 = 0x4_0140, array(8, 8), unordered;
        /// Tiler samples.
        IPA_CONTROL_VALUE_TILER: u64 = 0x4_0180, array(8, 8), unordered;
        /// Shader core samples.
        IPA_CONTROL_VALUE_SHADER: u64 = 0x4_01c0, array(8, 8), unordered;
    }
}
