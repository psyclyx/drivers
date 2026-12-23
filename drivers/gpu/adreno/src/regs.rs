//! Registers of the Adreno 619 "holi", in the four windows a host sees.
//!
//! Names and values follow Linux (`drivers/gpu/drm/msm/registers/adreno/`
//! `a6xx.xml` and `a6xx_gmu.xml`, and the vendor's `a6xx_reg.h`) without the
//! `A6XX_` prefix. 64-bit registers are declared as two halves because the
//! register bus is 32 bits wide.
//!
//! Linux numbers registers in dwords from the start of the GPU. Each map
//! below is written with those numbers and converts them to byte offsets
//! **within its own window**, so a window can be mapped on its own:
//!
//! | Map | Window | Offset from the GPU base |
//! |-----|--------|--------------------------|
//! | [`CORE`] | all core registers | 0 |
//! | [`WRAPPER`] | the GMU registers of a chip without a GMU | [`WRAPPER_BASE`] |
//! | [`GPUCC`] | two power registers that belong to the GDSC driver | [`GPUCC_BASE`] |
//! | [`CX_MISC`] | system cache controls, numbered from the window | [`CX_MISC_BASE`] |

use hw::Reg;

/// Bytes of the core window.
pub const CORE_LEN: usize = 0x4_0000;
/// The GMU-wrapper window's distance from the GPU base.
pub const WRAPPER_BASE: usize = 0x6_a000;
/// Bytes of the wrapper window that are the GPU driver's. The device tree
/// gives `0x30000`, but the rest overlaps the GPU clock controller.
pub const WRAPPER_LEN: usize = GPUCC_BASE - WRAPPER_BASE;
/// The GPU clock controller's distance from the GPU base.
pub const GPUCC_BASE: usize = 0x9_0000;
/// Bytes of the GPU clock controller.
pub const GPUCC_LEN: usize = 0x9000;
/// The `cx_misc` window's distance from the GPU base.
pub const CX_MISC_BASE: usize = 0x9_e000;
/// Bytes of the `cx_misc` window.
pub const CX_MISC_LEN: usize = 0x1000;

const fn core(number: usize) -> usize {
    number << 2
}
const fn wrapper(number: usize) -> usize {
    (number << 2) - WRAPPER_BASE
}
const fn gpucc(number: usize) -> usize {
    (number << 2) - GPUCC_BASE
}

/// The dword number of a core register, as packets and protection spans
/// name it.
#[must_use]
pub const fn number<T>(reg: Reg<T>) -> u32 {
    (reg.offset >> 2) as u32
}

hw::bitfield! {
    /// `RBBM_INT_0_STATUS`, `RBBM_INT_0_MASK` and `RBBM_INT_CLEAR_CMD`.
    pub struct RbbmInt0(u32) {
        RBBM_GPU_IDLE: [0],
        CP_AHB_ERROR: [1],
        RBBM_ATB_ASYNCFIFO_OVERFLOW: [6],
        RBBM_GPC_ERROR: [7],
        /// Preemption finished.
        CP_SW: [8],
        /// `CP_INTERRUPT_STATUS` says which.
        CP_HW_ERROR: [9],
        CP_CCU_FLUSH_DEPTH_TS: [10],
        CP_CCU_FLUSH_COLOR_TS: [11],
        CP_CCU_RESOLVE_TS: [12],
        CP_IB2: [13],
        CP_IB1: [14],
        CP_RB: [15],
        CP_RB_DONE_TS: [17],
        CP_WT_DONE_TS: [18],
        /// A fence written with the interrupt bit.
        CP_CACHE_FLUSH_TS: [20],
        RBBM_ATB_BUS_OVERFLOW: [22],
        RBBM_HANG_DETECT: [23],
        UCHE_OOB_ACCESS: [24],
        UCHE_TRAP_INTR: [25],
        DEBBUS_INTR_0: [26],
        DEBBUS_INTR_1: [27],
        /// Vendor name `A6XX_INT_TSB_WRITE_ERROR`; upstream lists it for
        /// a7xx only.
        TSBWRITEERROR: [28],
        ISDB_CPU_IRQ: [30],
        ISDB_UNDER_DEBUG: [31],
    }
}

hw::bitfield! {
    /// `CP_INTERRUPT_STATUS`.
    pub struct CpInt(u32) {
        CP_OPCODE_ERROR: [0],
        CP_UCODE_ERROR: [1],
        CP_HW_FAULT_ERROR: [2],
        CP_REGISTER_PROTECTION_ERROR: [4],
        CP_AHB_ERROR: [5],
        CP_VSD_PARITY_ERROR: [6],
        CP_ILLEGAL_INSTR_ERROR: [7],
    }
}

hw::bitfield! {
    /// `CP_PROTECT_STATUS`.
    pub struct CpProtectStatus(u32) {
        /// Register number.
        ADDR: [0..18],
        READ: [20],
        CP_HALTED: [21],
        ACCESS_VIOLATION: [22],
    }
}

hw::bitfield! {
    /// `CP_PROTECT_CNTL`.
    pub struct CpProtectCntl(u32) {
        ACCESS_PROT_EN: [0],
        ACCESS_FAULT_ON_VIOL_EN: [1],
        /// The last span reaches to the end of the register space.
        LAST_SPAN_INF_RANGE: [3],
    }
}

hw::bitfield! {
    /// One `CP_PROTECT_REG` span.
    pub struct CpProtect(u32) {
        /// First register number.
        BASE_ADDR: [0..18],
        /// Registers after the first.
        MASK_LEN: [18..31],
        /// Reads are refused as well as writes.
        READ: [31],
    }
}

hw::bitfield! {
    /// `CP_RB_CNTL`.
    pub struct CpRbCntl(u32) {
        /// log2 of the ring size in quadwords.
        BUFSZ: [0..6],
        /// log2 of the read pointer update block in quadwords.
        BLKSZ: [8..14],
        BUF_SWAP: [16..18],
        POLL_EN: [20],
        /// The CP does not write its read pointer to memory by itself.
        NO_UPDATE: [27],
        RPTR_WR_EN: [31],
    }
}

hw::bitfield! {
    /// `CP_SQE_CNTL`. Linux names no fields: it writes 1 to start and 3 to
    /// halt (`a6xx_hw_init()`, `a6xx_recover()`).
    pub struct SqeCntl(u32) {
        ENABLE: [0],
        HALT: [1],
    }
}

hw::bitfield! {
    /// `CP_CONTEXT_SWITCH_CNTL`.
    pub struct ContextSwitchCntl(u32) {
        STOP: [0],
        LEVEL: [6..8],
        USES_GMEM: [8],
        SKIP_SAVE_RESTORE: [9],
    }
}

hw::bitfield! {
    /// `CP_ROQ_THRESHOLDS_1`, in units of four dwords.
    pub struct RoqThresholds1(u32) {
        MRB_START: [0..8],
        VSD_START: [8..16],
        IB1_START: [16..24],
        IB2_START: [24..32],
    }
}

hw::bitfield! {
    /// `CP_ROQ_THRESHOLDS_2`, in units of four dwords.
    pub struct RoqThresholds2(u32) {
        SDS_START: [0..9],
        ROQ_SIZE: [16..32],
    }
}

hw::bitfield! {
    /// `CP_ROQ_AVAIL_IB1`.
    pub struct RoqAvail(u32) {
        REM: [16..32],
    }
}

hw::bitfield! {
    /// `RBBM_STATUS`.
    pub struct RbbmStatus(u32) {
        /// Set by the very read that looks. Ignored when checking for idle.
        CP_AHB_BUSY_CX_MASTER: [0],
        CP_AHB_BUSY_CP_MASTER: [1],
        CP_BUSY: [2],
        GFX_DBGC_BUSY: [3],
        VBIF_BUSY: [4],
        TSE_BUSY: [5],
        RAS_BUSY: [6],
        RB_BUSY: [7],
        CCU_BUSY: [8],
        A2D_BUSY: [9],
        LRZ_BUSY: [10],
        COM_DCOM_BUSY: [11],
        PC_DCALL_BUSY: [12],
        PC_VSD_BUSY: [13],
        TESS_BUSY: [14],
        VFD_BUSY: [15],
        VPC_BUSY: [16],
        UCHE_BUSY: [17],
        SP_BUSY: [18],
        TPL1_BUSY: [19],
        VSC_BUSY: [20],
        HLSQ_BUSY: [21],
        GPU_BUSY_IGN_AHB_CP: [22],
        GPU_BUSY_IGN_AHB: [23],
    }
}

hw::bitfield! {
    /// `RBBM_STATUS3`.
    pub struct RbbmStatus3(u32) {
        SMMU_STALLED_ON_FAULT: [24],
    }
}

hw::bitfield! {
    /// `RBBM_INTERFACE_HANG_INT_CNTL`. Linux writes `1 << 30 | threshold`.
    pub struct HangIntCntl(u32) {
        THRESHOLD: [0..30],
        ENABLE: [30],
    }
}

hw::bitfield! {
    /// `RBBM_SW_RESET_CMD`.
    pub struct SwResetCmd(u32) {
        RESET: [0],
    }
}

hw::bitfield! {
    /// `RBBM_GPR0_CNTL` on holi. Linux writes `0x1e0`
    /// (`a6xx_bus_clear_pending_transactions()`).
    pub struct Gpr0Cntl(u32) {
        HALT: [5..9],
    }
}

hw::bitfield! {
    /// `RBBM_VBIF_GX_RESET_STATUS`: `0xf0` once the halt is complete.
    pub struct VbifGxResetStatus(u32) {
        HALT_ACK: [4..8],
    }
}

hw::bitfield! {
    /// `RBBM_GBIF_HALT` and its acknowledgement.
    pub struct RbbmGbifHalt(u32) {
        GX_HALT: [0],
    }
}

hw::bitfield! {
    /// `GBIF_HALT` and `GBIF_HALT_ACK` (`A6XX_GBIF_CLIENT_HALT_MASK`,
    /// `A6XX_GBIF_ARB_HALT_MASK`).
    pub struct GbifHalt(u32) {
        /// Take no new requests from clients.
        CLIENT_HALT: [0],
        /// Drain everything already accepted.
        ARB_HALT: [1],
    }
}

hw::bitfield! {
    /// `RB_NC_MODE_CNTL`.
    pub struct RbNcModeCntl(u32) {
        MODE: [0],
        LOWER_BIT: [1..3],
        MIN_ACCESS_LENGTH: [3],
        AMSBC: [4],
        UPPER_BIT: [10],
        RGB565_PREDICATOR: [11],
        UNK12: [12..14],
    }
}

hw::bitfield! {
    /// `TPL1_NC_MODE_CNTL`.
    pub struct Tpl1NcModeCntl(u32) {
        MODE: [0],
        LOWER_BIT: [1..3],
        MIN_ACCESS_LENGTH: [3],
        UPPER_BIT: [4],
        UNK6: [6..8],
    }
}

hw::bitfield! {
    /// `GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL`. Unnamed in Linux; the vendor's
    /// `__do_config_hwcg` toggles bit 0.
    pub struct SptpracClockControl(u32) {
        SP_CLOCK_ON: [0],
    }
}

hw::bitfield! {
    /// `GMU_SPTPRAC_PWR_CLK_STATUS`.
    pub struct SptpracPwrClkStatus(u32) {
        SPTPRAC_GDSC_POWERING_OFF: [0],
        SPTPRAC_GDSC_POWERING_ON: [1],
        SPTPRAC_GDSC_POWER_OFF: [2],
        SPTPRAC_GDSC_POWER_ON: [3],
        SP_CLOCK_OFF: [4],
        GMU_UP_POWER_STATE: [5],
        GX_HM_GDSC_POWER_OFF: [6],
        GX_HM_CLK_OFF: [7],
    }
}

hw::bitfield! {
    /// `GPU_CC_GX_GDSCR` and `GPU_CC_CX_GDSCR` (`gdsc-regulator.c`).
    pub struct Gdscr(u32) {
        SW_COLLAPSE: [0],
        /// Keep register contents across the SPTPRAC power-off.
        RETAIN_FF_ENABLE: [11],
        PWR_ON: [31],
    }
}

/// `GMU_GX_SPTPRAC_POWER_CONTROL`: power SPTPRAC up.
pub const SPTPRAC_POWER_ON: u32 = 0x0077_8000;
/// `GMU_GX_SPTPRAC_POWER_CONTROL`: power SPTPRAC down.
pub const SPTPRAC_POWER_OFF: u32 = 0x0077_8001;

hw::regs! {
    /// The core window: RBBM, CP, UCHE, GBIF and the pipeline blocks.
    pub map CORE {
        /// Bus client priorities on parts with a VBIF-style gasket (holi).
        RBBM_VBIF_CLIENT_QOS_CNTL: u32 = core(0x010), unordered;
        /// Bus client priorities on GBIF parts. Not used on holi.
        RBBM_GBIF_CLIENT_QOS_CNTL: u32 = core(0x011), unordered;
        /// GX-side halt on GBIF parts. Never acknowledges on holi.
        RBBM_GBIF_HALT: RbbmGbifHalt = core(0x016), unordered;
        /// Acknowledges `RBBM_GBIF_HALT`.
        RBBM_GBIF_HALT_ACK: RbbmGbifHalt = core(0x017), unordered;
        /// GX-side bus halt request on holi.
        RBBM_GPR0_CNTL: Gpr0Cntl = core(0x018), unordered;
        /// Hang detector enable and threshold in core cycles.
        RBBM_INTERFACE_HANG_INT_CNTL: HangIntCntl = core(0x01f), unordered;
        /// Write one to clear a latched `RBBM_INT_0_STATUS` bit.
        RBBM_INT_CLEAR_CMD: RbbmInt0 = core(0x037), unordered;
        /// Interrupts that reach the line.
        RBBM_INT_0_MASK: RbbmInt0 = core(0x038), unordered;
        /// Second interrupt bank. Unused.
        RBBM_INT_2_MASK: u32 = core(0x03a), unordered;
        /// Reset of the whole core. SPTPRAC loses power with it.
        RBBM_SW_RESET_CMD: SwResetCmd = core(0x043), unordered;
        /// Per-block reset, first bank.
        RBBM_BLOCK_SW_RESET_CMD: u32 = core(0x045), unordered;
        /// Per-block reset, second bank.
        RBBM_BLOCK_SW_RESET_CMD2: u32 = core(0x046), unordered;
        /// Hardware clock gating master control.
        RBBM_CLOCK_CNTL: u32 = core(0x0ae), unordered;
        /// Clock gating control, SP0.
        RBBM_CLOCK_CNTL_SP0: u32 = core(0x0b0), unordered;
        /// Clock gating control 2, SP0.
        RBBM_CLOCK_CNTL2_SP0: u32 = core(0x0b4), unordered;
        /// Clock gating delay, SP0.
        RBBM_CLOCK_DELAY_SP0: u32 = core(0x0b8), unordered;
        /// Clock gating hysteresis, SP0.
        RBBM_CLOCK_HYST_SP0: u32 = core(0x0bc), unordered;
        /// Clock gating control, TP0.
        RBBM_CLOCK_CNTL_TP0: u32 = core(0x0c0), unordered;
        /// Clock gating control, TP1.
        RBBM_CLOCK_CNTL_TP1: u32 = core(0x0c1), unordered;
        /// Clock gating control 2, TP0.
        RBBM_CLOCK_CNTL2_TP0: u32 = core(0x0c4), unordered;
        /// Clock gating control 2, TP1.
        RBBM_CLOCK_CNTL2_TP1: u32 = core(0x0c5), unordered;
        /// Clock gating control 3, TP0.
        RBBM_CLOCK_CNTL3_TP0: u32 = core(0x0c8), unordered;
        /// Clock gating control 3, TP1.
        RBBM_CLOCK_CNTL3_TP1: u32 = core(0x0c9), unordered;
        /// Clock gating control 4, TP0.
        RBBM_CLOCK_CNTL4_TP0: u32 = core(0x0cc), unordered;
        /// Clock gating control 4, TP1.
        RBBM_CLOCK_CNTL4_TP1: u32 = core(0x0cd), unordered;
        /// Clock gating delay, TP0.
        RBBM_CLOCK_DELAY_TP0: u32 = core(0x0d0), unordered;
        /// Clock gating delay, TP1.
        RBBM_CLOCK_DELAY_TP1: u32 = core(0x0d1), unordered;
        /// Clock gating delay 2, TP0.
        RBBM_CLOCK_DELAY2_TP0: u32 = core(0x0d4), unordered;
        /// Clock gating delay 2, TP1.
        RBBM_CLOCK_DELAY2_TP1: u32 = core(0x0d5), unordered;
        /// Clock gating delay 3, TP0.
        RBBM_CLOCK_DELAY3_TP0: u32 = core(0x0d8), unordered;
        /// Clock gating delay 3, TP1.
        RBBM_CLOCK_DELAY3_TP1: u32 = core(0x0d9), unordered;
        /// Clock gating delay 4, TP0.
        RBBM_CLOCK_DELAY4_TP0: u32 = core(0x0dc), unordered;
        /// Clock gating delay 4, TP1.
        RBBM_CLOCK_DELAY4_TP1: u32 = core(0x0dd), unordered;
        /// Clock gating hysteresis, TP0.
        RBBM_CLOCK_HYST_TP0: u32 = core(0x0e0), unordered;
        /// Clock gating hysteresis, TP1.
        RBBM_CLOCK_HYST_TP1: u32 = core(0x0e1), unordered;
        /// Clock gating hysteresis 2, TP0.
        RBBM_CLOCK_HYST2_TP0: u32 = core(0x0e4), unordered;
        /// Clock gating hysteresis 2, TP1.
        RBBM_CLOCK_HYST2_TP1: u32 = core(0x0e5), unordered;
        /// Clock gating hysteresis 3, TP0.
        RBBM_CLOCK_HYST3_TP0: u32 = core(0x0e8), unordered;
        /// Clock gating hysteresis 3, TP1.
        RBBM_CLOCK_HYST3_TP1: u32 = core(0x0e9), unordered;
        /// Clock gating hysteresis 4, TP0.
        RBBM_CLOCK_HYST4_TP0: u32 = core(0x0ec), unordered;
        /// Clock gating hysteresis 4, TP1.
        RBBM_CLOCK_HYST4_TP1: u32 = core(0x0ed), unordered;
        /// Clock gating control, RB0.
        RBBM_CLOCK_CNTL_RB0: u32 = core(0x0f0), unordered;
        /// Clock gating control 2, RB0.
        RBBM_CLOCK_CNTL2_RB0: u32 = core(0x0f4), unordered;
        /// Clock gating control, CCU0.
        RBBM_CLOCK_CNTL_CCU0: u32 = core(0x0f8), unordered;
        /// Clock gating control, CCU1.
        RBBM_CLOCK_CNTL_CCU1: u32 = core(0x0f9), unordered;
        /// Clock gating control, CCU2.
        RBBM_CLOCK_CNTL_CCU2: u32 = core(0x0fa), unordered;
        /// Clock gating control, CCU3.
        RBBM_CLOCK_CNTL_CCU3: u32 = core(0x0fb), unordered;
        /// Clock gating hysteresis, RB CCU0.
        RBBM_CLOCK_HYST_RB_CCU0: u32 = core(0x100), unordered;
        /// Clock gating hysteresis, RB CCU1.
        RBBM_CLOCK_HYST_RB_CCU1: u32 = core(0x101), unordered;
        /// Clock gating hysteresis, RB CCU2.
        RBBM_CLOCK_HYST_RB_CCU2: u32 = core(0x102), unordered;
        /// Clock gating hysteresis, RB CCU3.
        RBBM_CLOCK_HYST_RB_CCU3: u32 = core(0x103), unordered;
        /// Clock gating control, RAC.
        RBBM_CLOCK_CNTL_RAC: u32 = core(0x104), unordered;
        /// Clock gating control 2, RAC.
        RBBM_CLOCK_CNTL2_RAC: u32 = core(0x105), unordered;
        /// Clock gating delay, RAC.
        RBBM_CLOCK_DELAY_RAC: u32 = core(0x106), unordered;
        /// Clock gating hysteresis, RAC.
        RBBM_CLOCK_HYST_RAC: u32 = core(0x107), unordered;
        /// Clock gating control, TSE RAS RBBM.
        RBBM_CLOCK_CNTL_TSE_RAS_RBBM: u32 = core(0x108), unordered;
        /// Clock gating delay, TSE RAS RBBM.
        RBBM_CLOCK_DELAY_TSE_RAS_RBBM: u32 = core(0x109), unordered;
        /// Clock gating hysteresis, TSE RAS RBBM.
        RBBM_CLOCK_HYST_TSE_RAS_RBBM: u32 = core(0x10a), unordered;
        /// Clock gating control, UCHE.
        RBBM_CLOCK_CNTL_UCHE: u32 = core(0x10b), unordered;
        /// Clock gating control 2, UCHE.
        RBBM_CLOCK_CNTL2_UCHE: u32 = core(0x10c), unordered;
        /// Clock gating control 3, UCHE.
        RBBM_CLOCK_CNTL3_UCHE: u32 = core(0x10d), unordered;
        /// Clock gating control 4, UCHE.
        RBBM_CLOCK_CNTL4_UCHE: u32 = core(0x10e), unordered;
        /// Clock gating delay, UCHE.
        RBBM_CLOCK_DELAY_UCHE: u32 = core(0x10f), unordered;
        /// Clock gating hysteresis, UCHE.
        RBBM_CLOCK_HYST_UCHE: u32 = core(0x110), unordered;
        /// Clock gating mode, VFD.
        RBBM_CLOCK_MODE_VFD: u32 = core(0x111), unordered;
        /// Clock gating delay, VFD.
        RBBM_CLOCK_DELAY_VFD: u32 = core(0x112), unordered;
        /// Clock gating hysteresis, VFD.
        RBBM_CLOCK_HYST_VFD: u32 = core(0x113), unordered;
        /// Clock gating mode, GPC.
        RBBM_CLOCK_MODE_GPC: u32 = core(0x114), unordered;
        /// Clock gating delay, GPC.
        RBBM_CLOCK_DELAY_GPC: u32 = core(0x115), unordered;
        /// Clock gating hysteresis, GPC.
        RBBM_CLOCK_HYST_GPC: u32 = core(0x116), unordered;
        /// Clock gating delay, HLSQ 2.
        RBBM_CLOCK_DELAY_HLSQ_2: u32 = core(0x117), unordered;
        /// Clock gating control, GMU GX.
        RBBM_CLOCK_CNTL_GMU_GX: u32 = core(0x118), unordered;
        /// Clock gating delay, GMU GX.
        RBBM_CLOCK_DELAY_GMU_GX: u32 = core(0x119), unordered;
        /// Clock gating hysteresis, GMU GX.
        RBBM_CLOCK_HYST_GMU_GX: u32 = core(0x11a), unordered;
        /// Clock gating mode, HLSQ.
        RBBM_CLOCK_MODE_HLSQ: u32 = core(0x11b), unordered;
        /// Clock gating delay, HLSQ.
        RBBM_CLOCK_DELAY_HLSQ: u32 = core(0x11c), unordered;
        /// Latched interrupt causes, whatever the mask says.
        RBBM_INT_0_STATUS: RbbmInt0 = core(0x201), unordered;
        /// Which blocks are busy.
        RBBM_STATUS: RbbmStatus = core(0x210), unordered;
        /// Whether a transaction is held by an SMMU fault.
        RBBM_STATUS3: RbbmStatus3 = core(0x213), unordered;
        /// Acknowledges `RBBM_GPR0_CNTL`.
        RBBM_VBIF_GX_RESET_STATUS: VbifGxResetStatus = core(0x215), unordered;
        /// CP performance counters, low halves.
        RBBM_PERFCTR_CP_0_LO: u32 = core(0x400), array(14, 8), unordered;
        /// CP performance counters, high halves.
        RBBM_PERFCTR_CP_0_HI: u32 = core(0x401), array(14, 8), unordered;
        /// Performance counter enable.
        RBBM_PERFCTR_CNTL: u32 = core(0x500), unordered;
        /// Blocks that count as busy for the busy counter.
        RBBM_PERFCTR_GPU_BUSY_MASKED: u32 = core(0x50b), unordered;
        /// Clear the performance counter memory.
        RBBM_PERFCTR_SRAM_INIT_CMD: u32 = core(0x50e), unordered;
        /// Bit 0 once the clear is done.
        RBBM_PERFCTR_SRAM_INIT_STATUS: u32 = core(0x50f), unordered;
        /// Compression layout seen by RBBM.
        RBBM_NC_MODE_CNTL: u32 = core(0x534), unordered;
        /// Ring address, low half.
        CP_RB_BASE: u32 = core(0x800), unordered;
        /// Ring address, high half.
        CP_RB_BASE_HI: u32 = core(0x801), unordered;
        /// Ring size and read pointer policy.
        CP_RB_CNTL: CpRbCntl = core(0x802), unordered;
        /// Read pointer shadow address, low half.
        CP_RB_RPTR_ADDR_LO: u32 = core(0x804), unordered;
        /// Read pointer shadow address, high half.
        CP_RB_RPTR_ADDR_HI: u32 = core(0x805), unordered;
        /// Next ring dword to fetch.
        CP_RB_RPTR: u32 = core(0x806), unordered;
        /// One past the last valid ring dword: the doorbell.
        CP_RB_WPTR: u32 = core(0x807);
        /// Starts and halts the microcode engine.
        CP_SQE_CNTL: SqeCntl = core(0x808);
        /// Detail of a CP hardware fault.
        CP_HW_FAULT: u32 = core(0x821), unordered;
        /// What stands behind `CP_HW_ERROR`.
        CP_INTERRUPT_STATUS: CpInt = core(0x823), unordered;
        /// The refused register access.
        CP_PROTECT_STATUS: CpProtectStatus = core(0x824), unordered;
        /// CP pipeline status.
        CP_STATUS_1: u32 = core(0x825), unordered;
        /// Microcode address, low half.
        CP_SQE_INSTR_BASE_LO: u32 = core(0x830), unordered;
        /// Microcode address, high half.
        CP_SQE_INSTR_BASE_HI: u32 = core(0x831), unordered;
        /// Bit 0 makes packet memory writes privileged.
        CP_MISC_CNTL: u32 = core(0x840), unordered;
        /// Debug overrides.
        CP_CHICKEN_DBG: u32 = core(0x841), unordered;
        /// Bit 0 selects 64-bit addresses.
        CP_ADDR_MODE_CNTL: u32 = core(0x842), unordered;
        /// Errata overrides.
        CP_DBG_ECO_CNTL: u32 = core(0x843), unordered;
        /// Automatic privilege. Absent on holi.
        CP_APRIV_CNTL: u32 = core(0x844), unordered;
        /// Register protection enable.
        CP_PROTECT_CNTL: CpProtectCntl = core(0x84f), unordered;
        /// Protected register spans.
        CP_PROTECT_REG: CpProtect = core(0x850), array(32, 4), unordered;
        /// Scratch registers.
        CP_SCRATCH_REG: u32 = core(0x883), array(8, 4), unordered;
        /// Preemption trigger.
        CP_CONTEXT_SWITCH_CNTL: ContextSwitchCntl = core(0x8a0), unordered;
        /// Preemption SMMU record address, low half.
        CP_CONTEXT_SWITCH_SMMU_INFO_LO: u32 = core(0x8a1), unordered;
        /// Preemption SMMU record address, high half.
        CP_CONTEXT_SWITCH_SMMU_INFO_HI: u32 = core(0x8a2), unordered;
        /// Privileged record, low half.
        CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR_LO: u32 = core(0x8a3), unordered;
        /// Privileged record, high half.
        CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR_HI: u32 = core(0x8a4), unordered;
        /// Secure record, low half.
        CP_CONTEXT_SWITCH_PRIV_SECURE_RESTORE_ADDR_LO: u32 = core(0x8a5), unordered;
        /// Secure record, high half.
        CP_CONTEXT_SWITCH_PRIV_SECURE_RESTORE_ADDR_HI: u32 = core(0x8a6), unordered;
        /// User record, low half.
        CP_CONTEXT_SWITCH_NON_PRIV_RESTORE_ADDR_LO: u32 = core(0x8a7), unordered;
        /// User record, high half.
        CP_CONTEXT_SWITCH_NON_PRIV_RESTORE_ADDR_HI: u32 = core(0x8a8), unordered;
        /// Preemption level that completed.
        CP_CONTEXT_SWITCH_LEVEL_STATUS: u32 = core(0x8ab), unordered;
        /// Reorder queue split, first half.
        CP_ROQ_THRESHOLDS_1: RoqThresholds1 = core(0x8c1), unordered;
        /// Reorder queue split, second half.
        CP_ROQ_THRESHOLDS_2: RoqThresholds2 = core(0x8c2), unordered;
        /// CP memory pool size.
        CP_MEM_POOL_SIZE: u32 = core(0x8c3), unordered;
        /// Event select of each CP counter.
        CP_PERFCTR_CP_SEL_0: u32 = core(0x8d0), array(14, 4), unordered;
        /// Selects what `CP_SQE_STAT_DATA` returns.
        CP_SQE_STAT_ADDR: u32 = core(0x908), unordered;
        /// Microcode engine state; index 1 is the refused opcode.
        CP_SQE_STAT_DATA: u32 = core(0x909), unordered;
        /// First-level indirect buffer, low half.
        CP_IB1_BASE: u32 = core(0x928), unordered;
        /// First-level indirect buffer, high half.
        CP_IB1_BASE_HI: u32 = core(0x929), unordered;
        /// Dwords left in it.
        CP_IB1_REM_SIZE: u32 = core(0x92a), unordered;
        /// Second-level indirect buffer, low half.
        CP_IB2_BASE: u32 = core(0x92b), unordered;
        /// Second-level indirect buffer, high half.
        CP_IB2_BASE_HI: u32 = core(0x92c), unordered;
        /// Dwords left in it.
        CP_IB2_REM_SIZE: u32 = core(0x92d), unordered;
        /// Prefetched but unconsumed first-level dwords.
        CP_ROQ_AVAIL_IB1: RoqAvail = core(0x949), unordered;
        /// 19.2 MHz counter, low half.
        CP_ALWAYS_ON_COUNTER_LO: u32 = core(0x980), unordered;
        /// 19.2 MHz counter, high half.
        CP_ALWAYS_ON_COUNTER_HI: u32 = core(0x981), unordered;
        /// Always-on ticks spent in this context, low then high half.
        CP_ALWAYS_ON_CONTEXT: u32 = core(0x982), array(2, 4), unordered;
        /// CP register bus control.
        CP_AHB_CNTL: u32 = core(0x98d), unordered;
        /// Which context's registers the host sees.
        CP_APERTURE_CNTL_HOST: u32 = core(0xa00), unordered;
        /// Bit 0 selects 64-bit addresses.
        VSC_ADDR_MODE_CNTL: u32 = core(0xc01), unordered;
        /// Bit 0 selects 64-bit addresses.
        UCHE_ADDR_MODE_CNTL: u32 = core(0xe00), unordered;
        /// Cache mode; bits 21 and up hold the highest bank bit.
        UCHE_MODE_CNTL: u32 = core(0xe01), unordered;
        /// Highest cached write address, low half.
        UCHE_WRITE_RANGE_MAX_LO: u32 = core(0xe05), unordered;
        /// Highest cached write address, high half.
        UCHE_WRITE_RANGE_MAX_HI: u32 = core(0xe06), unordered;
        /// Write-through window, low half.
        UCHE_WRITE_THRU_BASE_LO: u32 = core(0xe07), unordered;
        /// Write-through window, high half.
        UCHE_WRITE_THRU_BASE_HI: u32 = core(0xe08), unordered;
        /// Trap window, low half.
        UCHE_TRAP_BASE_LO: u32 = core(0xe09), unordered;
        /// Trap window, high half.
        UCHE_TRAP_BASE_HI: u32 = core(0xe0a), unordered;
        /// On-chip memory window start, low half.
        UCHE_GMEM_RANGE_MIN_LO: u32 = core(0xe0b), unordered;
        /// On-chip memory window start, high half.
        UCHE_GMEM_RANGE_MIN_HI: u32 = core(0xe0c), unordered;
        /// On-chip memory window end, low half.
        UCHE_GMEM_RANGE_MAX_LO: u32 = core(0xe0d), unordered;
        /// On-chip memory window end, high half.
        UCHE_GMEM_RANGE_MAX_HI: u32 = core(0xe0e), unordered;
        /// Cache way allocation.
        UCHE_CACHE_WAYS: u32 = core(0xe17), unordered;
        /// Texture filter cache control.
        UCHE_FILTER_CNTL: u32 = core(0xe18), unordered;
        /// Which client a UCHE fault came from.
        UCHE_CLIENT_PF: u32 = core(0xe19), unordered;
        /// UCHE to bus configuration.
        UCHE_GBIF_GX_CONFIG: u32 = core(0xe3a), unordered;
        /// Bus request limits per side.
        GBIF_QSB_SIDE0: u32 = core(0x3c03), array(4, 4), unordered;
        /// CX-side bus halt request.
        GBIF_HALT: GbifHalt = core(0x3c45), unordered;
        /// Acknowledges `GBIF_HALT`.
        GBIF_HALT_ACK: GbifHalt = core(0x3c46), unordered;
        /// Bit 0 selects 64-bit addresses.
        GRAS_ADDR_MODE_CNTL: u32 = core(0x8601), unordered;
        /// Bit 0 selects 64-bit addresses.
        RB_ADDR_MODE_CNTL: u32 = core(0x8e05), unordered;
        /// Compression layout seen by the render backend.
        RB_NC_MODE_CNTL: RbNcModeCntl = core(0x8e08), unordered;
        /// Save on-chip memory across preemption.
        RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE: u32 = core(0x8e50), unordered;
        /// Bit 0 selects 64-bit addresses.
        VPC_ADDR_MODE_CNTL: u32 = core(0x9601), unordered;
        /// Primitive FIFO threshold.
        PC_DBG_ECO_CNTL: u32 = core(0x9e00), unordered;
        /// Bit 0 selects 64-bit addresses.
        PC_ADDR_MODE_CNTL: u32 = core(0x9e01), unordered;
        /// Bit 0 selects 64-bit addresses.
        VFD_ADDR_MODE_CNTL: u32 = core(0xa601), unordered;
        /// Bit 0 selects 64-bit addresses.
        SP_ADDR_MODE_CNTL: u32 = core(0xae01), unordered;
        /// Compression layout seen by the shader core.
        SP_NC_MODE_CNTL: u32 = core(0xae02), unordered;
        /// Bit 0 selects 64-bit addresses.
        TPL1_ADDR_MODE_CNTL: u32 = core(0xb601), unordered;
        /// Compression layout seen by the texture unit.
        TPL1_NC_MODE_CNTL: Tpl1NcModeCntl = core(0xb604), unordered;
        /// Bit 0 selects 64-bit addresses.
        HLSQ_ADDR_MODE_CNTL: u32 = core(0xbe05), unordered;
        /// Zero leaves secure mode where the secure world permits it.
        RBBM_SECVID_TRUST_CNTL: u32 = core(0xf400), unordered;
        /// Content protection range, low half.
        RBBM_SECVID_TSB_TRUSTED_BASE_LO: u32 = core(0xf800), unordered;
        /// Content protection range, high half.
        RBBM_SECVID_TSB_TRUSTED_BASE_HI: u32 = core(0xf801), unordered;
        /// Content protection range size.
        RBBM_SECVID_TSB_TRUSTED_SIZE: u32 = core(0xf802), unordered;
        /// Content protection control.
        RBBM_SECVID_TSB_CNTL: u32 = core(0xf803), unordered;
        /// Bit 0 selects 64-bit addresses.
        RBBM_SECVID_TSB_ADDR_MODE_CNTL: u32 = core(0xf810), unordered;
    }
}

hw::regs! {
    /// The GMU registers that a chip without a GMU leaves to the host.
    pub map WRAPPER {
        /// SP clock control.
        GPU_GMU_GX_SPTPRAC_CLOCK_CONTROL: SptpracClockControl = wrapper(0x1a880), unordered;
        /// SPTPRAC power request: [`SPTPRAC_POWER_ON`] or [`SPTPRAC_POWER_OFF`].
        GMU_GX_SPTPRAC_POWER_CONTROL: u32 = wrapper(0x1a881), unordered;
        /// Enables the power counters.
        GMU_CX_GMU_POWER_COUNTER_ENABLE: u32 = wrapper(0x1f840), unordered;
        /// What counter 0 counts, in the low byte. `0x20` is GPU busy.
        GMU_CX_GMU_POWER_COUNTER_SELECT_0: u32 = wrapper(0x1f841), unordered;
        /// Busy counter, 19.2 MHz ticks, low half.
        GMU_CX_GMU_POWER_COUNTER_XOCLK_0_L: u32 = wrapper(0x1f844), unordered;
        /// Busy counter, high half.
        GMU_CX_GMU_POWER_COUNTER_XOCLK_0_H: u32 = wrapper(0x1f845), unordered;
        /// The GMU's always-on counter. Not usable on holi.
        GMU_ALWAYS_ON_COUNTER_L: u32 = wrapper(0x1f888), unordered;
        /// High half of the same.
        GMU_ALWAYS_ON_COUNTER_H: u32 = wrapper(0x1f889), unordered;
        /// Power and clock state of SPTPRAC and GX.
        GMU_SPTPRAC_PWR_CLK_STATUS: SptpracPwrClkStatus = wrapper(0x1f8d0), unordered;
        /// GMU clock gating mode. Written by upstream only.
        GPU_GMU_AO_GMU_CGC_MODE_CNTL: u32 = wrapper(0x23b09), unordered;
        /// GMU clock gating delay. Written by upstream only.
        GPU_GMU_AO_GMU_CGC_DELAY_CNTL: u32 = wrapper(0x23b0a), unordered;
        /// GMU clock gating hysteresis. Written by upstream only.
        GPU_GMU_AO_GMU_CGC_HYST_CNTL: u32 = wrapper(0x23b0b), unordered;
        /// Which busy signals feed the power counters.
        GPU_GMU_AO_GPU_CX_BUSY_MASK: u32 = wrapper(0x23b0e), unordered;
    }
}

hw::regs! {
    /// GPU clock controller registers that Linux's GPU driver reaches into.
    /// The GDSC driver owns them; they are here so that a trace can name
    /// them. The GPU driver does not write them.
    pub map GPUCC {
        /// GX power switch.
        GPU_CC_GX_GDSCR: Gdscr = gpucc(0x24403), unordered;
        /// CX power switch.
        GPU_CC_CX_GDSCR: Gdscr = gpucc(0x2441b), unordered;
        /// On-chip memory clamp and reset.
        GPU_CC_GX_DOMAIN_MISC: u32 = gpucc(0x24542), unordered;
    }
}

hw::regs! {
    /// System cache controls. Optional; the vendor writes 3 to the first.
    pub map CX_MISC {
        /// System cache enables.
        SYSTEM_CACHE_CNTL_0: u32 = core(0x1), unordered;
        /// System cache slice selection.
        SYSTEM_CACHE_CNTL_1: u32 = core(0x2), unordered;
    }
}
