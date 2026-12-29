//! Register windows (`gen8_reg.h`). Linux numbers registers from the GPU
//! base in words; [`number`] and the packets do the same.
//!
//! Four windows, because four blocks lose power at different times:
//!
//! | Window | Base | Readable while |
//! |--------|------|----------------|
//! | [`CORE`] | 0 | the core is on, `GBIF_*` always |
//! | [`GMU`] | [`GMU_BASE`] | CX is on |
//! | [`MISC`] | [`MISC_BASE`] | CX is on |
//! | [`RSCC`] | [`RSCC_BASE`] | CX is on |
use hw::Reg;

/// Bytes of the core window.
pub const CORE_LEN: usize = 0x4_0000;
/// Where the resource controller's window starts, from the GPU base (`gmu`
/// node, `rscc`).
pub const RSCC_BASE: usize = 0x5_0000;
/// Bytes of it.
pub const RSCC_LEN: usize = 0x1_0000;
/// Where the GMU's window starts, from the GPU base.
pub const GMU_BASE: usize = 0x6_d000;
/// Bytes of it.
pub const GMU_LEN: usize = 0x2_3000;
/// Where the window of the always-on glue starts (`cx_misc`).
pub const MISC_BASE: usize = 0x9_e000;
/// Bytes of it.
pub const MISC_LEN: usize = 0x2000;

const fn core(n: usize) -> usize {
    assert!(n * 4 < CORE_LEN);
    n * 4
}
const fn gmu(n: usize) -> usize {
    assert!(n * 4 >= GMU_BASE && n * 4 < GMU_BASE + GMU_LEN);
    n * 4 - GMU_BASE
}
const fn misc(n: usize) -> usize {
    assert!(n * 4 >= MISC_BASE && n * 4 < MISC_BASE + MISC_LEN);
    n * 4 - MISC_BASE
}

/// The number packets and tables use for a register of the core window.
#[must_use]
pub const fn number<T>(reg: Reg<T>) -> u32 {
    (reg.offset / 4) as u32
}

hw::bitfield! {
    /// `RBBM_INT_0_*` (`GEN8_INT_*`).
    pub struct RbbmInt0(u32) {
        GPU_IDLE: [0],
        /// The command processor hit a bus error on a register.
        AHB_ERROR: [1],
        CP_IPC_INT_0: [4],
        CP_IPC_INT_1: [5],
        ATB_ASYNCFIFO_OVERFLOW: [6],
        /// Programming the hardware rejects.
        GPC_ERROR: [7],
        CP_SW: [8],
        /// `CP_INTERRUPT_STATUS_GLOBAL` says which pipe.
        CP_HW_ERROR: [9],
        CCU_CLEAN_DEPTH_TS: [10],
        CCU_CLEAN_COLOR_TS: [11],
        CCU_RESOLVE_CLEAN_TS: [12],
        PM4_CP_INTERRUPT: [15],
        PM4_CP_INTERRUPT_LPAC: [16],
        RB_DONE_TS: [17],
        /// A cache clean with a timestamp and an interrupt has ended.
        CACHE_CLEAN_TS: [20],
        CACHE_CLEAN_TS_LPAC: [21],
        ATB_BUS_OVERFLOW: [22],
        /// Nothing moved for as long as `RBBM_INTERFACE_HANG_INT_CNTL` says.
        HANG_DETECT: [23],
        UCHE_OOB_ACCESS: [24],
        UCHE_TRAP: [25],
        DEBUG_BUS_0: [26],
        DEBUG_BUS_1: [27],
        TSB_WRITE_ERROR: [28],
        /// A stream used a feature that is fused off.
        SW_FUSE_VIOLATION: [29],
        ISDB_CPU_IRQ: [30],
        ISDB_UNDER_DEBUG: [31],
    }
}

hw::bitfield! {
    /// `RBBM_INTERFACE_HANG_INT_CNTL`. Linux writes `1 << 30 | cycles`.
    pub struct HangIntCntl(u32) {
        THRESHOLD: [0..28],
        ENABLE: [30],
    }
}

hw::bitfield! {
    /// `RBBM_CGC_P2S_STATUS`.
    pub struct P2sStatus(u32) {
        TXDONE: [0],
    }
}

hw::bitfield! {
    /// `CP_SQE_CNTL`. 1 runs the microcode, 3 stops it (`a8xx_recover()`).
    pub struct SqeCntl(u32) {
        ENABLE: [0],
        HALT: [1],
    }
}

hw::bitfield! {
    /// `CP_APERTURE_CNTL_HOST`.
    pub struct Aperture(u32) {
        PIPE: [12..16],
        SLICE: [16..19],
        USE_SLICE: [23],
    }
}

hw::bitfield! {
    /// `CP_PROTECT_CNTL_PIPE` (`GEN8_CP_PROTECT_DEFAULT`).
    pub struct ProtectCntl(u32) {
        ACCESS_PROT_EN: [0],
        ACCESS_FAULT_ON_VIOL_EN: [1],
        /// The last span reaches to the end of the register space.
        LAST_SPAN_INF_RANGE: [3],
        HALT_SQE_RANGE: [16..32],
    }
}

hw::bitfield! {
    /// `CP_PROTECT_REG_*`.
    pub struct Protect(u32) {
        FIRST: [0..18],
        /// Registers in the span, less one.
        COUNT: [18..31],
        /// Reads are refused too.
        NO_ACCESS: [31],
    }
}

hw::bitfield! {
    /// `CP_PROTECT_STATUS_PIPE`.
    pub struct ProtectStatus(u32) {
        ADDR: [0..18],
        READ: [20],
    }
}

hw::bitfield! {
    /// `CP_INTERRUPT_STATUS_GLOBAL`: one bit per pipe, from BR up.
    pub struct CpGlobalInt(u32) {
        HW_FAULT: [0..7],
        SW_FAULT: [16..23],
    }
}

hw::bitfield! {
    /// `CP_INTERRUPT_STATUS_PIPE` (`CP_SW_*`).
    pub struct CpPipeInt(u32) {
        CSF_RB_WRAP: [0],
        CSF_IB1_WRAP: [1],
        CSF_IB2_WRAP: [2],
        CSF_IB3_WRAP: [3],
        SDS_WRAP: [4],
        MRB_WRAP: [5],
        VSD_WRAP: [6],
        OPCODE_ERROR: [8],
        VSD_PARITY_ERROR: [9],
        REGISTER_PROTECTION_ERROR: [10],
        ILLEGAL_INSTRUCTION: [11],
        SMMU_FAULT: [12],
        VBIF_RESP_CLIENT: [13],
        VBIF_RESP_TYPE: [19],
        VBIF_RESP_READ: [21],
        VBIF_RESP: [22],
        RT_WROVF: [23],
        LRZ_RT_WROVF: [24],
        LRZ_RT_REFCNT_OVF: [25],
        LRZ_RT_CLR_RES_MISS: [26],
    }
}

hw::bitfield! {
    /// `GBIF_HALT` and `GBIF_HALT_ACK`.
    pub struct GbifHalt(u32) {
        /// Take no new requests from clients.
        CLIENT_HALT: [0],
        /// Drain everything already accepted.
        ARB_HALT: [1],
        /// Unnamed in Linux, set while the GMU starts
        /// (`gen8_gmu_register_config()`).
        BIT3: [3],
    }
}

hw::bitfield! {
    /// `GBIF_REINIT_DONE`.
    pub struct ReinitDone(u32) {
        GX_IDLE: [0],
    }
}

hw::bitfield! {
    /// `GMUCX_GFX_PWR_CLK_STATUS`.
    pub struct GfxPwrClkStatus(u32) {
        GX_GDSC_POWER_OFF: [0],
        GX_CLK_OFF: [1],
    }
}

impl GfxPwrClkStatus {
    /// Do registers of the core answer? (`gen8_gmu_gx_is_on()`)
    #[must_use]
    pub const fn is_on(self) -> bool {
        self.0.trailing_zeros() >= 2
    }
}

hw::bitfield! {
    /// `GMUCX_CM3_FW_INIT_RESULT`.
    pub struct FwInitResult(u32) {
        /// 0x100 once the firmware runs (`gen8_gmu_device_start()`).
        RESULT: [0..9],
        /// Anything but 0: the firmware has failed and waits for a reset
        /// (`poll_gmu_reg()`).
        RESET_STATUS: [9..12],
    }
}

hw::bitfield! {
    /// `GMUCX_GMU2HOST_INTR_*` (`HFI_IRQ_*`).
    pub struct HostIntr(u32) {
        /// A message or an acknowledgement. Unmasked only for a scheduler.
        MSGQ: [0],
        SIDEMSGQ: [1],
        /// Something for the log.
        DBGQ: [2],
        /// The GMU's processor crashed.
        CM3_FAULT: [15],
        /// Answers to requests, from bit 31 down.
        OOB: [16..32],
    }
}

hw::bitfield! {
    /// `GMUAO_AO_HOST_INTERRUPT_*` (`GMU_INT_*`).
    pub struct AoIntr(u32) {
        WDOG_BITE: [0],
        RSCC_COMP: [1],
        /// A write that the fence dropped.
        FENCE_ERR: [3],
        DBD_WAKEUP: [4],
        HOST_AHB_BUS_ERR: [5],
    }
}

hw::bitfield! {
    /// `GMUAO_RSCC_CONTROL_REQ` and `_ACK`.
    pub struct RsccControl(u32) {
        SLEEP: [0],
        WAKE: [1],
    }
}

hw::bitfield! {
    /// `GMUAO_GPU_CX_BUSY_STATUS`.
    pub struct CxBusyStatus(u32) {
        /// Anything but the register bus (`gen8_hw_isidle()`).
        GPU_BUSY_IGN_AHB: [23],
        /// Core, wrapper or command processor (`gen8_gmu_wait_for_idle()`).
        CX_GX_CP_BUSY_IGN_AHB: [30],
    }
}

hw::bitfield! {
    /// `GMUAO_AHB_FENCE_STATUS`.
    pub struct FenceStatus(u32) {
        WRITE_DROPPED_0: [0],
        WRITE_DROPPED_1: [1],
        BIT2: [2],
    }
}

hw::bitfield! {
    /// `GPU_CX_MISC_SW_FUSE_VALUE`.
    pub struct SwFuse(u32) {
        FASTBLEND: [0],
        LPAC: [1],
        RAYTRACING: [2],
    }
}

hw::bitfield! {
    /// `RSCC_RSC_STATUS0_DRV0`, as gen8.2 lays it out.
    pub struct RscStatus0(u32) {
        /// The controller sleeps (`gen8_rscc_sleep_sequence()`).
        ASLEEP: [30],
    }
}

hw::bitfield! {
    /// `RSCC_TCSn_DRV0_STATUS`.
    pub struct TcsStatus(u32) {
        /// No vote is on its way.
        IDLE: [0],
    }
}

/// `GMUCX_RPMH_POWER_STATE`: the core runs (`GPU_HW_ACTIVE`).
pub const IDLE_ACTIVE: u32 = 0;
/// The core is collapsed between frames (`GPU_HW_IFPC`).
pub const IDLE_IFPC: u32 = 3;
/// And the bus vote is at its least (`GPU_HW_MINBW`).
pub const IDLE_MINBW: u32 = 6;
/// Everything the GMU controls is off (`GPU_HW_SLUMBER`).
pub const IDLE_SLUMBER: u32 = 0xf;

hw::regs! {
    /// The core window. "Banked" registers belong to the pipe that
    /// [`CP_APERTURE_CNTL_HOST`] selects.
    pub map CORE {
        /// Priorities of the bus clients.
        RBBM_GBIF_CLIENT_QOS_CNTL: u32 = core(0x008), unordered;
        /// Clocks to wait before a block counts as idle.
        RBBM_WAIT_IDLE_CLOCKS_CNTL: u32 = core(0x010), unordered;
        /// The same, second bank.
        RBBM_WAIT_IDLE_CLOCKS_CNTL2: u32 = core(0x011), unordered;
        /// Which blocks are busy.
        RBBM_STATUS: u32 = core(0x012), unordered;
        /// Hang detector: enable, and threshold in core cycles.
        RBBM_INTERFACE_HANG_INT_CNTL: HangIntCntl = core(0x02f), unordered;
        /// Write one to clear a latched `RBBM_INT_0_STATUS` bit.
        RBBM_INT_CLEAR_CMD: RbbmInt0 = core(0x061), unordered;
        /// Interrupts that reach the line.
        RBBM_INT_0_MASK: RbbmInt0 = core(0x062), unordered;
        /// Latched interrupt causes.
        RBBM_INT_0_STATUS: RbbmInt0 = core(0x06a), unordered;
        /// Blocks left out of the reset at power collapse.
        RBBM_POWER_UP_RESET_SW_OVERRIDE: u32 = core(0x07d), unordered;
        /// The same for the binning pipe.
        RBBM_POWER_UP_RESET_SW_BV_OVERRIDE: u32 = core(0x07e), unordered;
        /// Clock gating: 1 holds it while the settings load.
        RBBM_CLOCK_CNTL_GLOBAL: u32 = core(0x09a), unordered;
        /// Load the clock gating settings.
        RBBM_CGC_GLOBAL_LOAD_CMD: u32 = core(0x09b), unordered;
        /// Send the settings to the slices.
        RBBM_CGC_P2S_TRIG_CMD: u32 = core(0x09c), unordered;
        /// How they are sent.
        RBBM_CGC_P2S_CNTL: u32 = core(0x09d), unordered;
        /// Whether they have arrived.
        RBBM_CGC_P2S_STATUS: P2sStatus = core(0x09f), unordered;
        /// Blocks that count as busy for the busy counter.
        RBBM_PERFCTR_GPU_BUSY_MASKED: u32 = core(0x19e), unordered;
        /// 1 once the performance counters are cleared.
        RBBM_PERFCTR_SRAM_INIT_STATUS: u32 = core(0x19f), unordered;
        /// Compression mode of the unsliced blocks.
        RBBM_NC_MODE_CNTL: u32 = core(0x440), unordered;
        /// Clear the performance counters.
        RBBM_PERFCTR_SRAM_INIT_CMD: u32 = core(0x449), unordered;
        /// Performance counters of the slices.
        RBBM_SLICE_PERFCTR_CNTL: u32 = core(0x500), unordered;
        /// Hang detector of the slices.
        RBBM_SLICE_INTERFACE_HANG_INT_CNTL: HangIntCntl = core(0x58f), unordered;
        /// Clear the performance counters of the slices.
        RBBM_SLICE_PERFCTR_SRAM_INIT_CMD: u32 = core(0x5e8), unordered;
        /// Compression mode of the slices.
        RBBM_SLICE_NC_MODE_CNTL: u32 = core(0x5ec), unordered;
        /// Ring address, low half.
        CP_RB_BASE_LO_GC: u32 = core(0x800), unordered;
        /// Ring address, high half.
        CP_RB_BASE_HI_GC: u32 = core(0x801), unordered;
        /// Ring size and read pointer block size.
        CP_RB_CNTL_GC: u32 = core(0x802), unordered;
        /// Where the BR thread stores its read pointer, low half.
        CP_RB_RPTR_ADDR_LO_BR: u32 = core(0x804), unordered;
        /// The high half.
        CP_RB_RPTR_ADDR_HI_BR: u32 = core(0x805), unordered;
        /// Read pointer of the BR thread.
        CP_RB_RPTR_BR: u32 = core(0x806), unordered;
        /// Write pointer. The GMU's fence guards it: see [`GMUAO_AHB_FENCE_STATUS`].
        CP_RB_WPTR_GC: u32 = core(0x807);
        /// Where the BV thread stores its read pointer, low half.
        CP_RB_RPTR_ADDR_LO_BV: u32 = core(0x808), unordered;
        /// The high half.
        CP_RB_RPTR_ADDR_HI_BV: u32 = core(0x809), unordered;
        /// Read pointer of the BV thread.
        CP_RB_RPTR_BV: u32 = core(0x80a), unordered;
        /// Change rings, and how.
        CP_CONTEXT_SWITCH_CNTL: u32 = core(0x8c0);
        /// Where the table of the ring to come is, low half.
        CP_CONTEXT_SWITCH_SMMU_INFO_LO: u32 = core(0x8c1), unordered;
        /// The high half.
        CP_CONTEXT_SWITCH_SMMU_INFO_HI: u32 = core(0x8c2), unordered;
        /// The record of the ring to come, low half.
        CP_CONTEXT_SWITCH_PNSR_ADDR_LO: u32 = core(0x8c3);
        /// The high half.
        CP_CONTEXT_SWITCH_PNSR_ADDR_HI: u32 = core(0x8c4);
        /// Its record of protected work, low half.
        CP_CONTEXT_SWITCH_PSR_ADDR_LO: u32 = core(0x8c5);
        /// The high half.
        CP_CONTEXT_SWITCH_PSR_ADDR_HI: u32 = core(0x8c6);
        /// The user's record, low half.
        CP_CONTEXT_SWITCH_NPR_ADDR_LO: u32 = core(0x8c7);
        /// The high half.
        CP_CONTEXT_SWITCH_NPR_ADDR_HI: u32 = core(0x8c8);
        /// Stream id of the low-priority compute ring.
        CP_SMMU_STREAM_ID_LPAC: u32 = core(0x814), unordered;
        /// Starts the microcode.
        CP_SQE_CNTL: SqeCntl = core(0x815);
        /// Microcode address, low half.
        CP_SQE_INSTR_BASE_LO: u32 = core(0x816), unordered;
        /// Microcode address, high half.
        CP_SQE_INSTR_BASE_HI: u32 = core(0x817), unordered;
        /// Which pipe and slice banked registers address.
        CP_APERTURE_CNTL_HOST: Aperture = core(0x81c), unordered;
        /// Kinds of access a pipe makes with privilege. Banked.
        CP_APRIV_CNTL_PIPE: u32 = core(0x84d), unordered;
        /// Register protection master control. Banked.
        CP_PROTECT_CNTL_PIPE: ProtectCntl = core(0x84e), unordered;
        /// The refused access. Banked.
        CP_PROTECT_STATUS_PIPE: ProtectStatus = core(0x84f), unordered;
        /// Register spans streams may not touch.
        CP_PROTECT_REG_GLOBAL: Protect = core(0x850), array(64, 4), unordered;
        /// The same per pipe. Only the last one is used. Banked.
        CP_PROTECT_REG_PIPE: Protect = core(0x8a0), array(16, 4), unordered;
        /// Bus faults of a pipe. Banked.
        CP_HW_FAULT_STATUS_PIPE: u32 = core(0x8b3), unordered;
        /// Which of them are reported. Banked.
        CP_HW_FAULT_STATUS_MASK_PIPE: u32 = core(0x8b4), unordered;
        /// Which pipe reported an error.
        CP_INTERRUPT_STATUS_GLOBAL: CpGlobalInt = core(0x8b5), unordered;
        /// Which pipes may.
        CP_INTERRUPT_STATUS_MASK_GLOBAL: CpGlobalInt = core(0x8b6), unordered;
        /// Command errors of a pipe. Banked.
        CP_INTERRUPT_STATUS_PIPE: CpPipeInt = core(0x8b7), unordered;
        /// Which of them are reported. Banked.
        CP_INTERRUPT_STATUS_MASK_PIPE: CpPipeInt = core(0x8b8), unordered;
        /// 19.2 MHz counter, low half.
        CP_ALWAYS_ON_COUNTER_LO: u32 = core(0x8e7), unordered;
        /// The high half.
        CP_ALWAYS_ON_COUNTER_HI: u32 = core(0x8e8), unordered;
        /// Selects a word of microcode state. Banked.
        CP_SQE_STAT_ADDR_PIPE: u32 = core(0x8f0), unordered;
        /// Reads it. Banked.
        CP_SQE_STAT_DATA_PIPE: u32 = core(0x8f1), unordered;
        /// Address in the first-level stream, low half. Banked.
        CP_IB1_BASE_LO_PIPE: u32 = core(0x900), unordered;
        /// The high half. Banked.
        CP_IB1_BASE_HI_PIPE: u32 = core(0x901), unordered;
        /// Words of it not fetched yet. Banked.
        CP_IB1_REM_SIZE_PIPE: u32 = core(0x902), unordered;
        /// Address in the second-level stream, low half. Banked.
        CP_IB2_BASE_LO_PIPE: u32 = core(0x904), unordered;
        /// The high half. Banked.
        CP_IB2_BASE_HI_PIPE: u32 = core(0x905), unordered;
        /// Words of it not fetched yet. Banked.
        CP_IB2_REM_SIZE_PIPE: u32 = core(0x906), unordered;
        /// Shared cache mode.
        UCHE_MODE_CNTL: u32 = core(0xe01), unordered;
        /// Ways per client class.
        UCHE_CACHE_WAYS: u32 = core(0xe04), unordered;
        /// Accesses above this bypass the cache, low half.
        UCHE_WRITE_THRU_BASE_LO: u32 = core(0xe06), unordered;
        /// The high half.
        UCHE_WRITE_THRU_BASE_HI: u32 = core(0xe07), unordered;
        /// Accesses above this raise the trap interrupt, low half.
        UCHE_TRAP_BASE_LO: u32 = core(0xe08), unordered;
        /// The high half.
        UCHE_TRAP_BASE_HI: u32 = core(0xe09), unordered;
        /// Idle time before attributes are written back.
        UCHE_VARB_IDLE_TIMEOUT: u32 = core(0xe10), unordered;
        /// Client of the last page fault.
        UCHE_CLIENT_PF: u32 = core(0xe11), unordered;
        /// Bus side of the shared cache.
        UCHE_GBIF_GX_CONFIG: u32 = core(0xe12), unordered;
        /// Workaround control.
        UCHE_HW_DBG_CNTL: u32 = core(0xe16), unordered;
        /// Slice cache mode.
        UCHE_CCHE_MODE_CNTL: u32 = core(0xf01), unordered;
        /// Slice cache ways.
        UCHE_CCHE_CACHE_WAYS: u32 = core(0xf02), unordered;
        /// As [`UCHE_WRITE_THRU_BASE_LO`], slice cache.
        UCHE_CCHE_WRITE_THRU_BASE_LO: u32 = core(0xf04), unordered;
        /// The high half.
        UCHE_CCHE_WRITE_THRU_BASE_HI: u32 = core(0xf05), unordered;
        /// As [`UCHE_TRAP_BASE_LO`], slice cache.
        UCHE_CCHE_TRAP_BASE_LO: u32 = core(0xf06), unordered;
        /// The high half.
        UCHE_CCHE_TRAP_BASE_HI: u32 = core(0xf07), unordered;
        /// Address of on-chip memory for graphics, low half.
        UCHE_CCHE_GC_GMEM_RANGE_MIN_LO: u32 = core(0xf08), unordered;
        /// The high half.
        UCHE_CCHE_GC_GMEM_RANGE_MIN_HI: u32 = core(0xf09), unordered;
        /// The same for low-priority compute, low half.
        UCHE_CCHE_LPAC_GMEM_RANGE_MIN_LO: u32 = core(0xf0a), unordered;
        /// The high half.
        UCHE_CCHE_LPAC_GMEM_RANGE_MIN_HI: u32 = core(0xf0b), unordered;
        /// Bus interface configuration.
        GBIF_CX_CONFIG: u32 = core(0x3c00), unordered;
        /// System cache ids, first bank.
        GBIF_SCACHE_CNTL0: u32 = core(0x3c01), unordered;
        /// System cache ids, second bank.
        GBIF_SCACHE_CNTL1: u32 = core(0x3c02), unordered;
        /// Outstanding requests, port 0.
        GBIF_QSB_SIDE0: u32 = core(0x3c03), unordered;
        /// Port 1.
        GBIF_QSB_SIDE1: u32 = core(0x3c04), unordered;
        /// Port 2.
        GBIF_QSB_SIDE2: u32 = core(0x3c05), unordered;
        /// Port 3.
        GBIF_QSB_SIDE3: u32 = core(0x3c06), unordered;
        /// Halt requests.
        GBIF_HALT: GbifHalt = core(0x3c45), unordered;
        /// Their acknowledgements.
        GBIF_HALT_ACK: GbifHalt = core(0x3c46), unordered;
        /// Allow a flush of what the core left behind.
        GBIF_REINIT_ENABLE: u32 = core(0x3c49), unordered;
        /// Start it, and see it done.
        GBIF_REINIT_DONE: ReinitDone = core(0x3c4a), unordered;
        /// Rasteriser front end workarounds. Banked.
        GRAS_TSEFE_DBG_ECO_CNTL: u32 = core(0x8600), unordered;
        /// Rasteriser memory layout. Banked.
        GRAS_NC_MODE_CNTL: u32 = core(0x8700), unordered;
        /// Rasteriser workarounds. Banked.
        GRAS_DBG_ECO_CNTL: u32 = core(0x8702), unordered;
        /// Render backend workarounds. Banked.
        RB_RBP_CNTL: u32 = core(0x8e01), unordered;
        /// Render backend workarounds. Banked.
        RB_DBG_ECO_CNTL: u32 = core(0x8e04), unordered;
        /// Colour cache workarounds. Banked.
        RB_CCU_DBG_ECO_CNTL: u32 = core(0x8e06), unordered;
        /// Colour cache mode. Banked.
        RB_CCU_CNTL: u32 = core(0x8e07), unordered;
        /// Colour cache memory layout. Banked.
        RB_CCU_NC_MODE_CNTL: u32 = core(0x8e08), unordered;
        /// On-chip memory a graphics stream may use. Writes in secure mode are lost. Banked.
        RB_GC_GMEM_PROTECT: u32 = core(0x8e09), unordered;
        /// The same for low-priority compute. Banked.
        RB_LPAC_GMEM_PROTECT: u32 = core(0x8e0a), unordered;
        /// Save on-chip memory at a preemption. Banked.
        RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE: u32 = core(0x8e50), unordered;
        /// Compression layout. Banked.
        RB_CMP_NC_MODE_CNTL: u32 = core(0x8f00), unordered;
        /// Resolve prefetch. Banked.
        RB_RESOLVE_PREFETCH_CNTL: u32 = core(0x8f01), unordered;
        /// Compression workarounds. Banked.
        RB_CMP_DBG_ECO_CNTL: u32 = core(0x8f02), unordered;
        /// Flat shading mode. Banked.
        VPC_FLATSHADE_MODE_CNTL: u32 = core(0x9741), unordered;
        /// Vertex stride in on-chip memory. Banked.
        PC_AUTO_VERTEX_STRIDE: u32 = core(0x9e0a), unordered;
        /// Visibility stream layout. Banked.
        PC_VIS_STREAM_CNTL: u32 = core(0x9e0d), unordered;
        /// Primitive control workarounds. Banked.
        PC_CHICKEN_BITS_3: u32 = core(0x9e22), unordered;
        /// Primitive control workarounds. Banked.
        PC_CHICKEN_BITS_4: u32 = core(0x9e23), unordered;
        /// Primitive control workarounds. Banked.
        PC_CHICKEN_BITS_1: u32 = core(0x9e50), unordered;
        /// Primitive control at a preemption. Banked.
        PC_CONTEXT_SWITCH_STABILIZE_CNTL_1: u32 = core(0x9e64), unordered;
        /// Primitive control workarounds. Banked.
        PC_CHICKEN_BITS_2: u32 = core(0x9f20), unordered;
        /// Vertex fetch workarounds. Banked.
        VFD_DBG_ECO_CNTL: u32 = core(0xa600), unordered;
        /// Vertex fetch arbitration. Banked.
        VFD_CB_BV_THRESHOLD: u32 = core(0xa639), unordered;
        /// Vertex fetch arbitration. Banked.
        VFD_CB_BR_THRESHOLD: u32 = core(0xa63a), unordered;
        /// Vertex fetch arbitration. Banked.
        VFD_CB_BUSY_REQ_CNT: u32 = core(0xa63b), unordered;
        /// Vertex fetch arbitration. Banked.
        VFD_CB_LP_REQ_CNT: u32 = core(0xa63c), unordered;
        /// Shader memory layout.
        SP_NC_MODE_CNTL: u32 = core(0xae02), unordered;
        /// Shader workarounds.
        SP_CHICKEN_BITS: u32 = core(0xae03), unordered;
        /// Shader workarounds.
        SP_SS_CHICKEN_BITS_0: u32 = core(0xae05), unordered;
        /// Shader workarounds.
        SP_CHICKEN_BITS_1: u32 = core(0xae08), unordered;
        /// Shader workarounds.
        SP_CHICKEN_BITS_2: u32 = core(0xae09), unordered;
        /// Shader workarounds.
        SP_CHICKEN_BITS_3: u32 = core(0xae0a), unordered;
        /// Shader stages that count.
        SP_PERFCTR_SHADER_MASK: u32 = core(0xae0f), unordered;
        /// Address of on-chip memory for graphics, low half.
        SP_HLSQ_GC_GMEM_RANGE_MIN_LO: u32 = core(0xae10), unordered;
        /// The high half.
        SP_HLSQ_GC_GMEM_RANGE_MIN_HI: u32 = core(0xae11), unordered;
        /// The same for low-priority compute, low half.
        SP_HLSQ_LPAC_GMEM_RANGE_MIN_LO: u32 = core(0xae12), unordered;
        /// The high half.
        SP_HLSQ_LPAC_GMEM_RANGE_MIN_HI: u32 = core(0xae13), unordered;
        /// Shader dispatch timeout.
        SP_HLSQ_TIMEOUT_THRESHOLD_DP: u32 = core(0xae6b), unordered;
        /// Shader dispatch workarounds.
        SP_HLSQ_DBG_ECO_CNTL: u32 = core(0xae6c), unordered;
        /// Which shader state a debug read returns.
        SP_READ_SEL: u32 = core(0xae6d), unordered;
        /// Shader dispatch workarounds.
        SP_HLSQ_DBG_ECO_CNTL_1: u32 = core(0xae73), unordered;
        /// Shader dispatch workarounds.
        SP_HLSQ_DBG_ECO_CNTL_2: u32 = core(0xae74), unordered;
        /// Shader dispatch workarounds.
        SP_HLSQ_DBG_ECO_CNTL_3: u32 = core(0xae76), unordered;
        /// Texture workarounds.
        TPL1_DBG_ECO_CNTL: u32 = core(0xb600), unordered;
        /// Texture workarounds.
        TPL1_DBG_ECO_CNTL1: u32 = core(0xb602), unordered;
        /// Texture memory layout.
        TPL1_NC_MODE_CNTL: u32 = core(0xb604), unordered;
        /// Bicubic filter weights.
        TPL1_BICUBIC_WEIGHTS_TABLE_0: u32 = core(0xb606), array(20, 4), unordered;
        /// Secure mode.
        RBBM_SECVID_TRUST_CNTL: u32 = core(0xf400), unordered;
        /// Secure address window, low half.
        RBBM_SECVID_TSB_TRUSTED_BASE_LO: u32 = core(0xf800), unordered;
        /// The high half.
        RBBM_SECVID_TSB_TRUSTED_BASE_HI: u32 = core(0xf801), unordered;
        /// Its size.
        RBBM_SECVID_TSB_TRUSTED_SIZE: u32 = core(0xf802), unordered;
        /// Its control.
        RBBM_SECVID_TSB_CNTL: u32 = core(0xf803), unordered;
        /// Which fused-off feature was used.
        RBBM_SW_FUSE_INT_STATUS: SwFuse = core(0x071), unordered;
        /// Which of them are reported.
        RBBM_SW_FUSE_INT_MASK: SwFuse = core(0x072), unordered;
        /// The register access that failed.
        CP_RL_ERROR_DETAILS_0: u32 = core(0x840), unordered;
        /// Its second word.
        CP_RL_ERROR_DETAILS_1: u32 = core(0x841), unordered;
    }
}

hw::regs! {
    /// The GMU window.
    pub map GMU {
        /// Instruction memory.
        GMU_CM3_ITCM_START: u32 = gmu(0x1b400), array(0x1000, 4), unordered;
        /// Data memory.
        GMU_CM3_DTCM_START: u32 = gmu(0x1c400), array(0x1000, 4), unordered;
        /// Instruction cache: 1 is off.
        GMUCX_ICACHE_CONFIG: u32 = gmu(0x1f400), unordered;
        /// Data cache: 1 is off.
        GMUCX_DCACHE_CONFIG: u32 = gmu(0x1f401), unordered;
        /// Write and read buffers: 1 is off.
        GMUCX_SYS_BUS_CONFIG: u32 = gmu(0x1f40f), unordered;
        /// Priority of the GMU's bus traffic.
        GMUCX_MRC_GBIF_QOS_CTRL: u32 = gmu(0x1f50b), unordered;
        /// 1 keeps the core powered while it changes rings.
        GMUCX_PWR_COL_PREEMPTION_KEEPALIVE: u32 = gmu(0x1f7e5), unordered;
        /// 1 keeps the core powered while the host looks at it.
        GMUCX_PWR_COL_KEEPALIVE: u32 = gmu(0x1f7e4), unordered;
        /// Whether the core has power and clocks.
        GMUCX_GFX_PWR_CLK_STATUS: GfxPwrClkStatus = gmu(0x1f7e8), unordered;
        /// Which [idle level](IDLE_IFPC) the firmware has reached.
        GMUCX_RPMH_POWER_STATE: u32 = gmu(0x1f7e9), unordered;
        /// Vote against power collapse of the bus.
        GMUCX_CX_FAL_INTF: u32 = gmu(0x1f7ec), unordered;
        /// The same for the next stage.
        GMUCX_CX_FALNEXT_INTF: u32 = gmu(0x1f7ed), unordered;
        /// 1 holds the GMU in reset.
        GMUCX_CM3_SYSRESET: u32 = gmu(0x1f800);
        /// Where the GMU boots from.
        GMUCX_CM3_BOOT_CONFIG: u32 = gmu(0x1f801), unordered;
        /// What the firmware says of itself.
        GMUCX_CM3_FW_INIT_RESULT: FwInitResult = gmu(0x1f81c), unordered;
        /// Core configuration, with the bit that requests the NMI handler.
        GMUCX_CM3_CFG: u32 = gmu(0x1f82d), unordered;
        /// Runs the power counters.
        GMUCX_POWER_COUNTER_ENABLE: u32 = gmu(0x1fc10), unordered;
        /// What counters 0 to 3 count, a byte each.
        GMUCX_POWER_COUNTER_SELECT_XOCLK_0: u32 = gmu(0x1fc40), unordered;
        /// What counters 4 to 7 count.
        GMUCX_POWER_COUNTER_SELECT_XOCLK_1: u32 = gmu(0x1fc41), unordered;
        /// Counter 0, low half.
        GMUCX_POWER_COUNTER_XOCLK_L_0: u32 = gmu(0x1fca0), unordered;
        /// The high half.
        GMUCX_POWER_COUNTER_XOCLK_H_0: u32 = gmu(0x1fca1), unordered;
        /// 1 once the queues are taken.
        GMUCX_HFI_CTRL_STATUS: u32 = gmu(0x1f980), unordered;
        /// 1 for one queue table.
        GMUCX_HFI_QTBL_INFO: u32 = gmu(0x1f984), unordered;
        /// Its address, in the GMU's space.
        GMUCX_HFI_QTBL_ADDR: u32 = gmu(0x1f985), unordered;
        /// Take the queues.
        GMUCX_HFI_CTRL_INIT: u32 = gmu(0x1f986);
        /// Clears causes.
        GMUCX_GMU2HOST_INTR_CLR: HostIntr = gmu(0x1f991), unordered;
        /// Causes, whether masked or not.
        GMUCX_GMU2HOST_INTR_INFO: HostIntr = gmu(0x1f992), unordered;
        /// Causes that do not reach the line.
        GMUCX_GMU2HOST_INTR_MASK: HostIntr = gmu(0x1f993), unordered;
        /// Bit 0 announces a message, bits 2 to 5 work for a ring. Bits 16
        /// and up are requests.
        GMUCX_HOST2GMU_INTR_SET: u32 = gmu(0x1f994);
        /// Address and size of the log.
        GMUCX_GENERAL_8: u32 = gmu(0x1f9c8), unordered;
        /// Write index of the log.
        GMUCX_GENERAL_9: u32 = gmu(0x1f9c9), unordered;
        /// Chip revision.
        GMUCX_GENERAL_10: u32 = gmu(0x1f9ca), unordered;
        /// Address of the scheduler's parameters (`GMU_VRB`).
        GMUCX_GENERAL_11: u32 = gmu(0x1f9cb), unordered;
        /// Clears causes.
        GMUAO_AO_HOST_INTERRUPT_CLR: AoIntr = gmu(0x23b04), unordered;
        /// Causes.
        GMUAO_AO_HOST_INTERRUPT_STATUS: AoIntr = gmu(0x23b05), unordered;
        /// Causes that do not reach the line.
        GMUAO_AO_HOST_INTERRUPT_MASK: AoIntr = gmu(0x23b06), unordered;
        /// Put the resource controller to sleep, or wake it.
        GMUAO_RSCC_CONTROL_REQ: RsccControl = gmu(0x23b07), unordered;
        /// Its answer.
        GMUAO_RSCC_CONTROL_ACK: RsccControl = gmu(0x23b08), unordered;
        /// Clock gating of the always-on blocks.
        GMUAO_CGC_MODE_CNTL: u32 = gmu(0x23b09), unordered;
        /// Its delay.
        GMUAO_CGC_DELAY_CNTL: u32 = gmu(0x23b0a), unordered;
        /// Its hysteresis.
        GMUAO_CGC_HYST_CNTL: u32 = gmu(0x23b0b), unordered;
        /// Whether anything is busy, readable while the core is off.
        GMUAO_GPU_CX_BUSY_STATUS: CxBusyStatus = gmu(0x23b0c), unordered;
        /// Which of it counts.
        GMUAO_GPU_CX_BUSY_MASK: u32 = gmu(0x23b0e), unordered;
        /// 0 while host accesses to the core are allowed.
        GMUAO_AHB_FENCE_CTRL: u32 = gmu(0x23b10), unordered;
        /// Registers whose writes are dropped otherwise.
        GMUAO_AHB_FENCE_RANGE_0: u32 = gmu(0x23b11), unordered;
        /// Whether the last such write was dropped.
        GMUAO_AHB_FENCE_STATUS: FenceStatus = gmu(0x23b13), unordered;
        /// Clears it.
        GMUAO_AHB_FENCE_STATUS_CLR: FenceStatus = gmu(0x23b14), unordered;
    }
}

hw::regs! {
    /// The window of the always-on glue.
    pub map MISC {
        /// Bus timeout, always-on port.
        GPU_CX_MISC_CX_AHB_AON_CNTL: u32 = misc(0x27810), unordered;
        /// GMU port.
        GPU_CX_MISC_CX_AHB_GMU_CNTL: u32 = misc(0x27811), unordered;
        /// Command processor port.
        GPU_CX_MISC_CX_AHB_CP_CNTL: u32 = misc(0x27812), unordered;
        /// SMMU port.
        GPU_CX_MISC_CX_AHB_VBIF_SMMU_CNTL: u32 = misc(0x27813), unordered;
        /// Host port.
        GPU_CX_MISC_CX_AHB_HOST_CNTL: u32 = misc(0x27814), unordered;
        /// Clears causes.
        GPU_CX_MISC_INT_CLEAR_CMD: u32 = misc(0x27831), unordered;
        /// Interrupts that reach the line.
        GPU_CX_MISC_INT_0_MASK: u32 = misc(0x27833), unordered;
        /// Seeds the always-on counter, low half.
        GPU_CX_MISC_AO_COUNTER_LO: u32 = misc(0x27880), unordered;
        /// The high half.
        GPU_CX_MISC_AO_COUNTER_HI: u32 = misc(0x27881), unordered;
        /// Slices this part has.
        GPU_CX_MISC_SLICE_ENABLE_FINAL: u32 = misc(0x27887), unordered;
        /// Features this part has.
        GPU_CX_MISC_SW_FUSE_VALUE: SwFuse = misc(0x27c00), unordered;
    }
}

hw::regs! {
    /// The resource controller's window.
    pub map RSCC {
        /// Asleep or awake.
        RSCC_RSC_STATUS0_DRV0: RscStatus0 = 0x4 * 4, unordered;
        /// 0 while no sequence runs.
        RSCC_SEQ_BUSY_DRV0: u32 = 0x101 * 4, unordered;
        /// Votes on their way.
        RSCC_TCS_DRV0_STATUS: TcsStatus = 0x34a * 4, array(10, TCS_STRIDE), unordered;
    }
}

/// Bytes from one `RSCC_TCSn_DRV0_STATUS` to the next.
pub const TCS_STRIDE: usize = 0xa8 * 4;
/// How many there are.
pub const TCS_COUNT: usize = 10;
