//! What differs per chip, as a table (vendor `adreno-gpulist.h` and the
//! lists in `adreno_gen8.c`).
use crate::hfi::{ClxDomain, Mitigation};
use crate::regs::{self, Protect, number};
use crate::sqe::Record;
use hw::Reg;

/// The pipes that banked registers belong to (`enum adreno_pipe_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Pipe {
    /// Registers that are not banked.
    None = 0,
    /// The rendering thread.
    Br = 1,
    /// The binning thread.
    Bv = 2,
    /// Low-priority compute.
    Lpac = 3,
    /// Ray tracing queue 0.
    Aqe0 = 4,
    /// Ray tracing queue 1.
    Aqe1 = 5,
    /// Data engine, rendering.
    DdeBr = 6,
    /// Data engine, binning.
    DdeBv = 7,
}

impl Pipe {
    /// All of them, in the order Linux programs them.
    pub const ALL: [Self; 8] = [
        Self::None,
        Self::Br,
        Self::Bv,
        Self::Lpac,
        Self::Aqe0,
        Self::Aqe1,
        Self::DdeBr,
        Self::DdeBv,
    ];
    /// Those with a command processor thread.
    #[must_use]
    pub fn threads() -> &'static [Self] {
        &Self::ALL[1..]
    }
    /// Its bit in a mask of pipes.
    #[must_use]
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }
}

const SHARED: u8 = Pipe::None.bit();
const BR: u8 = Pipe::Br.bit();
const BOTH: u8 = BR | Pipe::Bv.bit();
const LPAC: u8 = Pipe::Lpac.bit();
const EVERY: u8 = 0xfe;

/// One static register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Byte offset in the core window.
    pub offset: usize,
    /// What Linux writes.
    pub value: u32,
    /// The pipes to write it for.
    pub pipes: u8,
}

/// Registers the user streams may not write, and may not read either if
/// `secret`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    /// Which `CP_PROTECT_REG_GLOBAL`.
    pub slot: u8,
    /// First register number.
    pub first: u32,
    /// Last register number.
    pub last: u32,
    /// Refuse reads too.
    pub secret: bool,
}

impl Span {
    /// The register value, or `None` if the span does not fit one.
    #[must_use]
    pub const fn encode(&self) -> Option<Protect> {
        if self.last > 0x3_ffff || self.last < self.first || self.last - self.first > 0x1fff {
            return None;
        }
        Some(
            Protect(0)
                .with(Protect::FIRST, self.first)
                .with(Protect::COUNT, self.last - self.first)
                .with(Protect::NO_ACCESS, self.secret as u32),
        )
    }
}

/// How the display controller and the GPU agree on compressed surfaces
/// (`qcom,ubwc-mode`), and the memory behind it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ubwc {
    /// `KGSL_UBWC_3_0`.
    V3,
    /// `KGSL_UBWC_4_0`.
    V4,
    /// `KGSL_UBWC_5_0`.
    V5,
    /// `KGSL_UBWC_6_0`.
    V6,
}

/// The board's memory, from the device tree and the DDR type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Memory {
    /// `qcom,ubwc-mode`.
    pub ubwc: Ubwc,
    /// Smallest burst is 64 bytes and not 32 (`qcom,min-access-length`).
    pub burst_64: bool,
    /// Highest address bit that selects a bank, 13 to 20. The chip's row has
    /// the default; LPDDR4 parts need 14 (`gen8_init()`).
    pub highest_bank_bit: u8,
}

/// One chip.
#[derive(Debug)]
pub struct Chip {
    /// Chip id from the device tree (`qcom,chipid`).
    pub id: u32,
    /// Its name.
    pub name: &'static str,
    /// What the GMU firmware is told (`ADRENO_GMU_REV`).
    pub gmu_revision: u32,
    /// Slices the design has. Parts may have fewer.
    pub slices: u8,
    /// Bytes of on-chip memory.
    pub gmem: u32,
    /// Where streams see it.
    pub gmem_base: u64,
    /// Address bits a stream can use.
    pub va_bits: u8,
    /// Channels to memory.
    pub ddr_channels: u32,
    /// Default for [`Memory::highest_bank_bit`].
    pub highest_bank_bit: u8,
    /// Core cycles without movement before the hang interrupt.
    pub hang_cycles: u32,
    /// What saving a context takes if the microcode does not say.
    pub record: Record,
    /// How long a compute stream may run whose context has asked for
    /// patience, in milliseconds (`cl_no_ft_timeout_ms`).
    pub long_compute_ms: u32,
    /// Hub clock while the GMU starts.
    pub hub_hz: u32,
    /// Time after which the interconnect gives up on a register access.
    pub noc_timeout_us: u32,
    /// Memory level in kB/s from which the memory controller runs in
    /// performance mode.
    pub perfmode_kbps: u32,
    /// Throttle levels of the battery current limiter.
    pub bcl: u32,
    /// Static registers.
    pub statics: &'static [Write],
    /// Weights 1 to 19 of the bicubic filter.
    pub bicubic: &'static [u32; 19],
    /// Bus interface, set before the GMU starts.
    pub gbif: &'static [Write],
    /// `GMUCX_MRC_GBIF_QOS_CTRL`.
    pub mrc_qos: u32,
    /// `GMUAO_CGC_*`: mode, delay, hysteresis.
    pub gating: [u32; 3],
    /// Protected registers. The last one extends to the end of the space.
    pub protect: &'static [Span],
    /// Register numbers restored after a collapse between frames. The
    /// protection registers in use come after them.
    pub restore_ifpc: &'static [u32],
    /// Those also restored at a preemption.
    pub restore: &'static [u32],
    /// Banked registers restored at both, with their pipes.
    pub restore_banked: &'static [(u32, u8)],
    /// Current limits per domain (`gen8_2_0_clx_table`).
    pub clx: [ClxDomain; 2],
    /// What happens when they are exceeded.
    pub mitigations: &'static [Mitigation],
}

const fn w<T>(reg: Reg<T>, value: u32, pipes: u8) -> Write {
    Write {
        offset: reg.offset,
        value,
        pipes,
    }
}
const fn n<T>(reg: Reg<T>) -> u32 {
    number(reg)
}
const fn span(slot: u8, first: u32, last: u32, secret: u32) -> Span {
    Span {
        slot,
        first,
        last,
        secret: secret == 1,
    }
}

/// `gen8_2_0_nonctxt_regs`.
const GEN8_2_STATICS: &[Write] = &[
    w(regs::CP_SMMU_STREAM_ID_LPAC, 0x0000_0101, SHARED),
    w(regs::GRAS_DBG_ECO_CNTL, 0x0000_0800, BOTH),
    w(regs::GRAS_TSEFE_DBG_ECO_CNTL, 0x0020_0000, BOTH),
    w(regs::PC_AUTO_VERTEX_STRIDE, 0x0000_0001, BOTH),
    w(regs::PC_VIS_STREAM_CNTL, 0x1001_0000, BOTH),
    w(regs::PC_CONTEXT_SWITCH_STABILIZE_CNTL_1, 0x0000_0002, BOTH),
    w(regs::PC_CHICKEN_BITS_1, 0x0000_0003, BOTH),
    w(regs::PC_CHICKEN_BITS_2, 0x0000_0200, BOTH),
    w(regs::PC_CHICKEN_BITS_3, 0x0050_0000, BOTH),
    w(regs::PC_CHICKEN_BITS_4, 0x0050_0050, BOTH),
    w(regs::RB_RBP_CNTL, 1 << 5 | 1 << 6, BOTH),
    w(regs::RB_CCU_CNTL, 0x0000_0068, BR),
    w(regs::RB_CCU_DBG_ECO_CNTL, 0x0000_2200, BR),
    w(regs::RB_DBG_ECO_CNTL, 1 << 17, BOTH),
    w(regs::RB_GC_GMEM_PROTECT, 0x1200_0000, BR),
    w(regs::RB_RESOLVE_PREFETCH_CNTL, 0x0000_0007, BR),
    w(regs::RB_CMP_DBG_ECO_CNTL, 0x0000_4000, BR),
    w(regs::RBBM_NC_MODE_CNTL, 0x0000_0001, SHARED),
    w(regs::RBBM_SLICE_PERFCTR_CNTL, 1 << 0, SHARED),
    w(regs::RBBM_SLICE_NC_MODE_CNTL, 0x0000_0001, SHARED),
    w(regs::RBBM_POWER_UP_RESET_SW_OVERRIDE, 0x7080_9060, SHARED),
    w(
        regs::RBBM_POWER_UP_RESET_SW_BV_OVERRIDE,
        0x3000_0000,
        SHARED,
    ),
    w(regs::RBBM_WAIT_IDLE_CLOCKS_CNTL, 0x0000_0030, SHARED),
    w(regs::RBBM_WAIT_IDLE_CLOCKS_CNTL2, 0x0000_0030, SHARED),
    w(regs::RBBM_INTERFACE_HANG_INT_CNTL, 0x0fff_ffff, SHARED),
    w(regs::RBBM_GBIF_CLIENT_QOS_CNTL, 0x2212_2212, SHARED),
    w(regs::RBBM_CGC_P2S_CNTL, 0x0000_0040, SHARED),
    w(regs::SP_CHICKEN_BITS, 1 << 26, SHARED),
    w(regs::SP_SS_CHICKEN_BITS_0, 1 << 3, SHARED),
    w(regs::SP_CHICKEN_BITS_1, 1 << 3, SHARED),
    w(regs::SP_CHICKEN_BITS_2, 0xc2_0800, SHARED),
    w(regs::SP_CHICKEN_BITS_3, 0x0030_0000, SHARED),
    w(regs::SP_PERFCTR_SHADER_MASK, 0x0000_003f, SHARED),
    w(regs::SP_HLSQ_DBG_ECO_CNTL, 1 << 14, SHARED),
    w(regs::SP_HLSQ_DBG_ECO_CNTL_1, 1 << 17, SHARED),
    w(regs::SP_HLSQ_DBG_ECO_CNTL_2, 1 << 24, SHARED),
    w(regs::SP_HLSQ_DBG_ECO_CNTL_3, 1 << 7, SHARED),
    w(regs::SP_HLSQ_TIMEOUT_THRESHOLD_DP, 0x0000_0080, SHARED),
    w(regs::SP_READ_SEL, 0x0001_ff00, SHARED),
    w(regs::TPL1_DBG_ECO_CNTL, 0x1010_0000, SHARED),
    w(regs::TPL1_DBG_ECO_CNTL1, 0x0400_0720, SHARED),
    w(regs::UCHE_MODE_CNTL, 0x8008_0000, SHARED),
    w(regs::UCHE_CCHE_MODE_CNTL, 0x0000_1000, SHARED),
    w(regs::UCHE_CCHE_CACHE_WAYS, 0x0000_0800, SHARED),
    w(regs::UCHE_GBIF_GX_CONFIG, 0x0102_40e0, SHARED),
    w(regs::UCHE_VARB_IDLE_TIMEOUT, 0x0000_0020, SHARED),
    w(regs::VFD_DBG_ECO_CNTL, 0x0000_8000, BOTH),
    w(regs::VFD_CB_BV_THRESHOLD, 0x0050_0050, BOTH),
    w(regs::VFD_CB_BR_THRESHOLD, 0x0060_0060, BOTH),
    w(regs::VFD_CB_BUSY_REQ_CNT, 0x0020_0020, BOTH),
    w(regs::VFD_CB_LP_REQ_CNT, 0x0000_0020, BOTH),
    w(regs::VPC_FLATSHADE_MODE_CNTL, 0x0000_0001, BOTH),
];

/// `gen8_0_0_bicubic_regs`.
const BICUBIC: [u32; 19] = [
    0x3fe0_5ff4,
    0x3fa0_ebee,
    0x3f51_93ed,
    0x3f02_43f0,
    0x0000_0000,
    0x3fd0_93e8,
    0x3f41_33dc,
    0x3ea1_dfdb,
    0x3e02_83e0,
    0x0000_ac2b,
    0x0000_f01d,
    0x0011_4412,
    0x0021_980a,
    0x0051_ec05,
    0x0000_380e,
    0x3ff0_9001,
    0x3fc1_0bfa,
    0x3f91_93f7,
    0x3f72_27f7,
];

/// `gen8_0_0_gbif_cx_regs`, without the one register of the GMU.
const GBIF: &[Write] = &[
    w(regs::GBIF_QSB_SIDE0, 0x0007_1e20, SHARED),
    w(regs::GBIF_QSB_SIDE1, 0x0007_1e20, SHARED),
    w(regs::GBIF_QSB_SIDE2, 0x0007_1e20, SHARED),
    w(regs::GBIF_QSB_SIDE3, 0x0007_1e20, SHARED),
    w(regs::GBIF_CX_CONFIG, 0x2002_3000, SHARED),
];

/// `gen8_2_0_protected_regs`.
const GEN8_2_PROTECT: &[Span] = &[
    span(0, 0x00008, 0x003a3, 0),
    span(1, 0x003b4, 0x0043f, 0),
    span(2, 0x00440, 0x0045f, 1),
    span(3, 0x00580, 0x005df, 0),
    span(4, 0x005e0, 0x006ff, 1),
    span(5, 0x0074a, 0x0074f, 0),
    span(6, 0x00759, 0x00774, 0),
    span(7, 0x00775, 0x0077f, 1),
    span(8, 0x00789, 0x00789, 0),
    span(9, 0x0078c, 0x0079f, 0),
    span(10, 0x00800, 0x00829, 1),
    span(11, 0x00837, 0x008e6, 1),
    span(12, 0x008e7, 0x009b0, 0),
    span(13, 0x008ec, 0x009af, 1),
    span(14, 0x009b1, 0x00c01, 1),
    span(15, 0x00c07, 0x00c0f, 1),
    span(16, 0x00ce0, 0x00ce1, 0),
    span(17, 0x00df0, 0x00df0, 0),
    span(18, 0x00df1, 0x00df1, 1),
    span(19, 0x00e01, 0x00e01, 1),
    span(20, 0x00e03, 0x02e02, 1),
    span(21, 0x03c00, 0x03cc5, 1),
    span(22, 0x03cc6, 0x03cff, 0),
    span(23, 0x03d00, 0x05cff, 1),
    span(24, 0x08600, 0x087ff, 1),
    span(25, 0x08e00, 0x08eff, 1),
    span(26, 0x08f00, 0x08f00, 0),
    span(27, 0x08f01, 0x090bf, 1),
    span(28, 0x09600, 0x097ff, 1),
    span(29, 0x0981a, 0x09aff, 0),
    span(30, 0x09e00, 0x09fff, 1),
    span(31, 0x0a600, 0x0a7ff, 1),
    span(32, 0x0a82e, 0x0a82e, 1),
    span(33, 0x0ae00, 0x0ae00, 1),
    span(34, 0x0ae02, 0x0ae06, 1),
    span(35, 0x0ae08, 0x0ae0e, 1),
    span(36, 0x0ae10, 0x0aecf, 1),
    span(37, 0x0aed0, 0x0aeff, 0),
    span(38, 0x0af00, 0x0b17f, 1),
    span(39, 0x0b600, 0x0d5ff, 1),
    span(40, 0x0dc00, 0x0fbff, 1),
    span(41, 0x0fc00, 0x11bff, 0),
    span(42, 0x18400, 0x1843f, 1),
    span(43, 0x18440, 0x1857f, 0),
    span(44, 0x18580, 0x1a57f, 1),
    span(45, 0x1b400, 0x1d3ff, 1),
    span(46, 0x1f400, 0x1f877, 1),
    span(47, 0x1f878, 0x1fd7f, 0),
    span(48, 0x1f930, 0x1fc59, 1),
    span(49, 0x1fd80, 0x21d7f, 1),
    span(50, 0x27800, 0x2787f, 1),
    span(51, 0x27880, 0x27c05, 0),
    span(52, 0x27882, 0x2788b, 1),
    span(63, 0x27c06, 0x27c06, 1),
];

/// `gen8_2_0_ifpc_pwrup_reglist`, without the protection registers.
const GEN8_2_RESTORE_IFPC: &[u32] = &[
    n(regs::RBBM_NC_MODE_CNTL),
    n(regs::RBBM_SLICE_NC_MODE_CNTL),
    n(regs::SP_NC_MODE_CNTL),
    n(regs::SP_CHICKEN_BITS),
    n(regs::SP_SS_CHICKEN_BITS_0),
    n(regs::SP_CHICKEN_BITS_1),
    n(regs::SP_CHICKEN_BITS_2),
    n(regs::SP_CHICKEN_BITS_3),
    n(regs::SP_PERFCTR_SHADER_MASK),
    n(regs::RBBM_SLICE_PERFCTR_CNTL),
    n(regs::RBBM_SLICE_INTERFACE_HANG_INT_CNTL),
    n(regs::SP_HLSQ_DBG_ECO_CNTL),
    n(regs::SP_HLSQ_DBG_ECO_CNTL_1),
    n(regs::SP_HLSQ_DBG_ECO_CNTL_2),
    n(regs::SP_HLSQ_DBG_ECO_CNTL_3),
    n(regs::SP_HLSQ_LPAC_GMEM_RANGE_MIN_LO),
    n(regs::SP_HLSQ_LPAC_GMEM_RANGE_MIN_HI),
    n(regs::CP_INTERRUPT_STATUS_MASK_GLOBAL),
];

/// `gen8_2_0_pwrup_reglist`, without the filter weights.
const GEN8_2_RESTORE: &[u32] = &[
    n(regs::SP_HLSQ_TIMEOUT_THRESHOLD_DP),
    n(regs::SP_READ_SEL),
    n(regs::UCHE_MODE_CNTL),
    n(regs::UCHE_VARB_IDLE_TIMEOUT),
    n(regs::UCHE_GBIF_GX_CONFIG),
    n(regs::UCHE_CCHE_MODE_CNTL),
    n(regs::UCHE_CCHE_CACHE_WAYS),
    n(regs::UCHE_CACHE_WAYS),
    n(regs::UCHE_CCHE_GC_GMEM_RANGE_MIN_LO),
    n(regs::UCHE_CCHE_GC_GMEM_RANGE_MIN_HI),
    n(regs::UCHE_CCHE_LPAC_GMEM_RANGE_MIN_LO),
    n(regs::UCHE_CCHE_LPAC_GMEM_RANGE_MIN_HI),
    n(regs::UCHE_CCHE_TRAP_BASE_LO),
    n(regs::UCHE_CCHE_TRAP_BASE_HI),
    n(regs::UCHE_CCHE_WRITE_THRU_BASE_LO),
    n(regs::UCHE_CCHE_WRITE_THRU_BASE_HI),
    n(regs::UCHE_HW_DBG_CNTL),
    n(regs::UCHE_WRITE_THRU_BASE_LO),
    n(regs::UCHE_WRITE_THRU_BASE_HI),
    n(regs::UCHE_TRAP_BASE_LO),
    n(regs::UCHE_TRAP_BASE_HI),
    n(regs::UCHE_CLIENT_PF),
    n(regs::RB_CMP_NC_MODE_CNTL),
    n(regs::SP_HLSQ_GC_GMEM_RANGE_MIN_LO),
    n(regs::SP_HLSQ_GC_GMEM_RANGE_MIN_HI),
    n(regs::TPL1_NC_MODE_CNTL),
    n(regs::TPL1_DBG_ECO_CNTL),
    n(regs::TPL1_DBG_ECO_CNTL1),
];

/// `gen8_2_0_pwrup_extlist`.
const GEN8_2_RESTORE_BANKED: &[(u32, u8)] = &[
    (n(regs::GRAS_TSEFE_DBG_ECO_CNTL), BOTH),
    (n(regs::GRAS_NC_MODE_CNTL), BOTH),
    (n(regs::GRAS_DBG_ECO_CNTL), BOTH),
    (n(regs::PC_AUTO_VERTEX_STRIDE), BOTH),
    (n(regs::PC_CHICKEN_BITS_1), BOTH),
    (n(regs::PC_CHICKEN_BITS_2), BOTH),
    (n(regs::PC_CHICKEN_BITS_3), BOTH),
    (n(regs::PC_CHICKEN_BITS_4), BOTH),
    (n(regs::PC_CONTEXT_SWITCH_STABILIZE_CNTL_1), BOTH),
    (n(regs::PC_VIS_STREAM_CNTL), BOTH),
    (n(regs::RB_CCU_CNTL), BR),
    (n(regs::RB_CCU_DBG_ECO_CNTL), BR),
    (n(regs::RB_CCU_NC_MODE_CNTL), BR),
    (n(regs::RB_CMP_NC_MODE_CNTL), BR),
    (n(regs::RB_RBP_CNTL), BOTH),
    (n(regs::RB_RESOLVE_PREFETCH_CNTL), BR),
    (n(regs::RB_DBG_ECO_CNTL), BOTH),
    (n(regs::RB_CMP_DBG_ECO_CNTL), BR),
    (n(regs::VFD_DBG_ECO_CNTL), BOTH),
    (n(regs::VFD_CB_BV_THRESHOLD), BOTH),
    (n(regs::VFD_CB_BR_THRESHOLD), BOTH),
    (n(regs::VFD_CB_BUSY_REQ_CNT), BOTH),
    (n(regs::VFD_CB_LP_REQ_CNT), BOTH),
    (n(regs::VPC_FLATSHADE_MODE_CNTL), BOTH),
    (n(regs::CP_HW_FAULT_STATUS_MASK_PIPE), EVERY),
    (n(regs::CP_INTERRUPT_STATUS_MASK_PIPE), EVERY),
    (n(regs::CP_PROTECT_CNTL_PIPE), BOTH | LPAC),
    (n(regs::CP_PROTECT_REG_PIPE.at(15, 4)), BOTH | LPAC),
    (n(regs::RB_GC_GMEM_PROTECT), BR),
    (n(regs::RB_LPAC_GMEM_PROTECT), BR),
    (n(regs::RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE), BR),
];

/// `gen8_2_0_limits_mit_tbl`.
const GEN8_2_MITIGATIONS: [Mitigation; 4] = [
    Mitigation::new(Mitigation::IFF, Mitigation::GX, true, 0xc, 5, 6000),
    Mitigation::new(Mitigation::IFF, Mitigation::MX, true, 0x9, 2000, 6000),
    Mitigation::new(Mitigation::PCLX, Mitigation::GX, true, 7, 3, 30_000),
    Mitigation::new(Mitigation::PCLX, Mitigation::MX, false, 7, 3, 6000),
];

/// The chips this crate drives.
pub const CHIPS: &[Chip] = &[Chip {
    id: 0x4405_0a01,
    name: "Adreno 840 v2 (gen8.2.1)",
    gmu_revision: 0x0802_0100,
    slices: 3,
    gmem: 18 << 20,
    gmem_base: 64 << 20,
    va_bits: 49,
    ddr_channels: 4,
    highest_bank_bit: 16,
    hang_cycles: 0xcf_ffff,
    record: Record {
        total: 19_708,
        aqe: 16,
        whole: true,
    },
    long_compute_ms: 6500,
    hub_hz: 150_000_000,
    noc_timeout_us: 3410,
    // MHZ_TO_KBPS(2736, 4)
    perfmode_kbps: 2736 * 1_000_000 / 1024 * 4,
    bcl: 62 << 15 | 75 << 8 | 83 << 1 | 1,
    statics: GEN8_2_STATICS,
    bicubic: &BICUBIC,
    gbif: GBIF,
    mrc_qos: 0x33,
    gating: [0x0222_0000, 0x0011_0111, 0x0005_5555],
    protect: GEN8_2_PROTECT,
    restore_ifpc: GEN8_2_RESTORE_IFPC,
    restore: GEN8_2_RESTORE,
    restore_banked: GEN8_2_RESTORE_BANKED,
    clx: [ClxDomain::new(5, 100), ClxDomain::new(1, 50)],
    mitigations: &GEN8_2_MITIGATIONS,
}];

/// Everything above this address raises the trap interrupt
/// (`GEN8_UCHE_TRAP_BASE`).
pub const TRAP_BASE: u64 = 0x1_ffff_ffff_f000;

/// Where protected content would be mapped (`KGSL_IOMMU_SECURE_BASE32`).
/// Protected contexts are not driven; the window is set as Linux sets it.
pub const SECURE_BASE: u64 = 0xf000_0000;
/// Its size.
pub const SECURE_SIZE: u32 = 0xffff_f000;

impl Chip {
    /// The row of a chip.
    #[must_use]
    pub fn find(id: u32) -> Option<&'static Self> {
        CHIPS.iter().find(|c| c.id == id)
    }

    /// The timeout of register accesses inside the GPU, as the logarithm of
    /// hub cycles: the largest that ends before the interconnect gives up
    /// (`adreno_get_ahb_timeout_val()`).
    #[must_use]
    pub const fn ahb_timeout(&self) -> u32 {
        let cycles = self.hub_hz / 1_000_000 * self.noc_timeout_us;
        // An exact power of two would end at the same time.
        (cycles - 1).ilog2()
    }

    /// Registers restored between frames: Linux's list, then the protection
    /// registers in use.
    pub fn ifpc_list(&self) -> impl Iterator<Item = u32> + '_ {
        let protect = |s: &Span| number(regs::CP_PROTECT_REG_GLOBAL) + u32::from(s.slot);
        let fixed = self.restore_ifpc.iter().copied();
        fixed.chain(self.protect.iter().map(protect))
    }

    /// Registers also restored at a preemption: Linux's list, then the
    /// filter weights, 0 to 19.
    pub fn restore_list(&self) -> impl Iterator<Item = u32> + '_ {
        let weights = number(regs::TPL1_BICUBIC_WEIGHTS_TABLE_0);
        let fixed = self.restore.iter().copied();
        fixed.chain(weights..=weights + self.bicubic.len() as u32)
    }

    /// Banked registers restored at both, pipe by pipe.
    pub fn banked_list(&self) -> impl Iterator<Item = (Pipe, u32)> + '_ {
        Pipe::threads().iter().flat_map(|&pipe| {
            let mine = self.restore_banked.iter();
            mine.filter(move |(_, pipes)| pipes & pipe.bit() != 0)
                .map(move |&(reg, _)| (pipe, reg))
        })
    }
}

impl Memory {
    /// The OnePlus 15's: UBWC 6, 32-byte bursts, LPDDR5.
    #[must_use]
    pub const fn for_chip(chip: &Chip) -> Self {
        Self {
            ubwc: Ubwc::V6,
            burst_64: false,
            highest_bank_bit: chip.highest_bank_bit,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spans_encode_in_order() {
        let c = &CHIPS[0];
        assert_eq!(c.protect.len(), 54);
        assert!(c.protect.iter().all(|s| s.encode().is_some()));
        assert!(c.protect.windows(2).all(|w| w[0].slot < w[1].slot));
        assert_eq!(c.protect[53].encode().unwrap().0, 0x8002_7c06);
        assert_eq!(c.protect[0].encode().unwrap().0, 0x0e6c_0008);
    }

    #[test]
    fn derived_values_are_linuxs() {
        let c = &CHIPS[0];
        assert_eq!(c.ahb_timeout(), 18);
        assert_eq!(c.perfmode_kbps, 10_687_500);
        assert_eq!(c.gmem_base, u64::from(c.gmem).next_multiple_of(64 << 20));
        assert_eq!(c.ifpc_list().count(), 72);
        assert_eq!(c.restore_list().count(), 48);
    }

    #[test]
    fn chips_are_found_by_id() {
        assert!(Chip::find(0x4405_0a01).is_some());
        assert!(Chip::find(0x0601_0900).is_none());
    }
}
