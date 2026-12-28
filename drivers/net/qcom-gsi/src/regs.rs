//! GSI 2.11, relative to the GSI register aperture. linux:
//! reg/gsi_reg-v4.11.c and gsi_reg_v2.h. A single AP execution environment.
use crate::{Error, Result};
use hw::{Mmio, Reg};
pub mod v5;
hw::regs! {
    /// Firmware interface, AP context and GPI/GCI ring windows.
    pub map GSI {
        /// Core enable and clock selection.
        GSI_CFG: u32 = 0;
        /// Peripheral register address low.
        GSI_PERIPH_BASE_ADDR_LSB: u32 = 0x18, unordered;
        /// Peripheral register address high.
        GSI_PERIPH_BASE_ADDR_MSB: u32 = 0x1c, unordered;
        /// Backpressure matrix row low.
        IC_BCK_PRS_LSB: u32 = 0xa0, array(11,8), unordered;
        /// Backpressure matrix row high.
        IC_BCK_PRS_MSB: u32 = 0xa4, array(11,8), unordered;
        /// ch cmd entry point.
        IRAM_PTR_CH_CMD: u32 = 0x400, unordered;
        /// ee generic cmd entry point.
        IRAM_PTR_EE_GENERIC_CMD: u32 = 0x404, unordered;
        /// tlv ch not full entry point.
        IRAM_PTR_TLV_CH_NOT_FULL: u32 = 0x408, unordered;
        /// msi db entry point.
        IRAM_PTR_MSI_DB: u32 = 0x414, unordered;
        /// ch db entry point.
        IRAM_PTR_CH_DB: u32 = 0x418, unordered;
        /// ev db entry point.
        IRAM_PTR_EV_DB: u32 = 0x41c, unordered;
        /// new re entry point.
        IRAM_PTR_NEW_RE: u32 = 0x420, unordered;
        /// ch dis comp entry point.
        IRAM_PTR_CH_DIS_COMP: u32 = 0x424, unordered;
        /// ch empty entry point.
        IRAM_PTR_CH_EMPTY: u32 = 0x428, unordered;
        /// event gen comp entry point.
        IRAM_PTR_EVENT_GEN_COMP: u32 = 0x42c, unordered;
        /// periph if tlv in 0 entry point.
        IRAM_PTR_PERIPH_IF_TLV_IN_0: u32 = 0x430, unordered;
        /// periph if tlv in 2 entry point.
        IRAM_PTR_PERIPH_IF_TLV_IN_2: u32 = 0x434, unordered;
        /// periph if tlv in 1 entry point.
        IRAM_PTR_PERIPH_IF_TLV_IN_1: u32 = 0x438, unordered;
        /// timer expired entry point.
        IRAM_PTR_TIMER_EXPIRED: u32 = 0x43c, unordered;
        /// write eng comp entry point.
        IRAM_PTR_WRITE_ENG_COMP: u32 = 0x440, unordered;
        /// read eng comp entry point.
        IRAM_PTR_READ_ENG_COMP: u32 = 0x444, unordered;
        /// uc gp int entry point.
        IRAM_PTR_UC_GP_INT: u32 = 0x448, unordered;
        /// int mod stopped entry point.
        IRAM_PTR_INT_MOD_STOPPED: u32 = 0x44c, unordered;
        /// Microcontroller enable.
        GSI_MCS_CFG: u32 = 0xb000;
        /// Cross-EE channel IRQ mask.
        INTER_EE_SRC_CH_IRQ_MSK: u32 = 0xc020, unordered;
        /// Cross-EE event control IRQ mask.
        INTER_EE_SRC_EV_CH_IRQ_MSK: u32 = 0xc024, unordered;
        /// Control and state.
        CH_C_CNTXT_0: u32 = 0xf000, array(32,128), unordered;
        /// Ring length in bytes.
        CH_C_CNTXT_1: u32 = 0xf004, array(32,128), unordered;
        /// Ring base low.
        CH_C_CNTXT_2: u32 = 0xf008, array(32,128), unordered;
        /// Ring base high.
        CH_C_CNTXT_3: u32 = 0xf00c, array(32,128), unordered;
        /// Device read pointer low.
        CH_C_CNTXT_4: u32 = 0xf010, array(32,128), unordered;
        /// Device read pointer high.
        CH_C_CNTXT_5: u32 = 0xf014, array(32,128), unordered;
        /// Doorbell pointer low.
        CH_C_CNTXT_6: u32 = 0xf018, array(32,128), unordered;
        /// Doorbell pointer high.
        CH_C_CNTXT_7: u32 = 0xf01c, array(32,128), unordered;
        /// Channel scheduling and prefetch.
        CH_C_QOS: u32 = 0xf05c, array(32,128), unordered;
        /// Channel scratch word 0.
        CH_C_SCRATCH_0: u32 = 0xf060, array(32,128), unordered;
        /// Channel scratch word 1.
        CH_C_SCRATCH_1: u32 = 0xf064, array(32,128), unordered;
        /// Channel scratch word 2.
        CH_C_SCRATCH_2: u32 = 0xf068, array(32,128), unordered;
        /// Channel scratch word 3.
        CH_C_SCRATCH_3: u32 = 0xf06c, array(32,128), unordered;
        /// Control and state.
        EV_CH_E_CNTXT_0: u32 = 0x10000, array(32,128), unordered;
        /// Ring length in bytes.
        EV_CH_E_CNTXT_1: u32 = 0x10004, array(32,128), unordered;
        /// Ring base low.
        EV_CH_E_CNTXT_2: u32 = 0x10008, array(32,128), unordered;
        /// Ring base high.
        EV_CH_E_CNTXT_3: u32 = 0x1000c, array(32,128), unordered;
        /// Device read pointer low.
        EV_CH_E_CNTXT_4: u32 = 0x10010, array(32,128), unordered;
        /// Device read pointer high.
        EV_CH_E_CNTXT_5: u32 = 0x10014, array(32,128), unordered;
        /// Doorbell pointer low.
        EV_CH_E_CNTXT_6: u32 = 0x10018, array(32,128), unordered;
        /// Doorbell pointer high.
        EV_CH_E_CNTXT_7: u32 = 0x1001c, array(32,128), unordered;
        /// Interrupt moderation.
        EV_CH_E_CNTXT_8: u32 = 0x10020, array(32,128), unordered;
        /// MSI vector.
        EV_CH_E_CNTXT_9: u32 = 0x10024, array(32,128), unordered;
        /// MSI address low.
        EV_CH_E_CNTXT_10: u32 = 0x10028, array(32,128), unordered;
        /// MSI address high.
        EV_CH_E_CNTXT_11: u32 = 0x1002c, array(32,128), unordered;
        /// Read pointer update address low.
        EV_CH_E_CNTXT_12: u32 = 0x10030, array(32,128), unordered;
        /// Read pointer update address high.
        EV_CH_E_CNTXT_13: u32 = 0x10034, array(32,128), unordered;
        /// Event scratch word zero.
        EV_CH_E_SCRATCH_0: u32 = 0x10048, array(32,128), unordered;
        /// Event scratch word one.
        EV_CH_E_SCRATCH_1: u32 = 0x1004c, array(32,128), unordered;
        /// Next transfer descriptor.
        CH_DOORBELL_0: u32 = 0x11000, array(32,8);
        /// Transfer address high.
        CH_DOORBELL_1: u32 = 0x11004, array(32,8), unordered;
        /// Last recycled event descriptor.
        EV_CH_DOORBELL_0: u32 = 0x11100, array(32,8);
        /// Recycled address high.
        EV_CH_DOORBELL_1: u32 = 0x11104, array(32,8), unordered;
        /// Firmware ready.
        GSI_STATUS: u32 = 0x12000, unordered;
        /// Channel command.
        CH_CMD: u32 = 0x12008;
        /// Event ring command.
        EV_CH_CMD: u32 = 0x12010;
        /// Execution environment command.
        GENERIC_CMD: u32 = 0x12018;
        /// Hardware limits.
        HW_PARAM_2: u32 = 0x12040, unordered;
        /// Firmware revision.
        GSI_SW_VERSION: u32 = 0x12044, unordered;
        /// IRQ classes.
        CNTXT_TYPE_IRQ: u32 = 0x12080, unordered;
        /// IRQ class mask.
        CNTXT_TYPE_IRQ_MSK: u32 = 0x12088, unordered;
        /// Channel command completion.
        CNTXT_SRC_CH_IRQ: u32 = 0x12090, unordered;
        /// Event command completion.
        CNTXT_SRC_EV_CH_IRQ: u32 = 0x12094, unordered;
        /// Channel command mask.
        CNTXT_SRC_CH_IRQ_MSK: u32 = 0x12098, unordered;
        /// Event command mask.
        CNTXT_SRC_EV_CH_IRQ_MSK: u32 = 0x1209c, unordered;
        /// Acknowledge channel command.
        CNTXT_SRC_CH_IRQ_CLR: u32 = 0x120a0, unordered;
        /// Acknowledge event command.
        CNTXT_SRC_EV_CH_IRQ_CLR: u32 = 0x120a4, unordered;
        /// Event notification.
        CNTXT_SRC_IEOB_IRQ: u32 = 0x120b0, unordered;
        /// Event interrupt mask.
        CNTXT_SRC_IEOB_IRQ_MSK: u32 = 0x120b8, unordered;
        /// Acknowledge event notification.
        CNTXT_SRC_IEOB_IRQ_CLR: u32 = 0x120c0, unordered;
        /// Global interrupts.
        CNTXT_GLOB_IRQ_STTS: u32 = 0x12100, unordered;
        /// Global interrupt enables.
        CNTXT_GLOB_IRQ_EN: u32 = 0x12108, unordered;
        /// Acknowledge global interrupts.
        CNTXT_GLOB_IRQ_CLR: u32 = 0x12110, unordered;
        /// Engine interrupts.
        CNTXT_GSI_IRQ_STTS: u32 = 0x12118, unordered;
        /// Engine interrupt enables.
        CNTXT_GSI_IRQ_EN: u32 = 0x12120, unordered;
        /// Acknowledge engine interrupts.
        CNTXT_GSI_IRQ_CLR: u32 = 0x12128, unordered;
        /// Interrupt delivery mode.
        CNTXT_INTSET: u32 = 0x12180, unordered;
        /// Error context and reason.
        ERROR_LOG: u32 = 0x12200, unordered;
        /// Release error log.
        ERROR_LOG_CLR: u32 = 0x12210, unordered;
        /// Firmware return and USB/MHI parameters.
        CNTXT_SCRATCH_0: u32 = 0x12400, unordered;
    }
}

/// Minimum aperture length.
pub const BYTES: usize = 0x12404;
hw::bitfield! {
    /// CH_C_CNTXT_0.
    pub struct ChannelContext(u32) {
        /// Channel protocol low bits.
        PROTOCOL: [0..3],
        /// Producer direction.
        DIRECTION: [3],
        /// Execution environment.
        EE: [4..8],
        /// Virtual channel.
        ID: [8..13],
        /// Channel protocol high bit.
        MSB: [13],
        /// Event ring index.
        EVENT: [14..19],
        /// Channel state.
        STATE: [20..24],
        /// Entry size in bytes.
        SIZE: [24..32],
    }
}

hw::bitfield! {
    /// EV_CH_E_CNTXT_0.
    pub struct EventContext(u32) {
        /// Event protocol.
        PROTOCOL: [0..4],
        /// Execution environment.
        EE: [4..8],
        /// Virtual event.
        ID: [8..16],
        /// Wired interrupt mode.
        INTERRUPT: [16],
        /// Event ring state.
        STATE: [20..24],
        /// Entry size in bytes.
        SIZE: [24..32],
    }
}

hw::bitfield! {
    /// CH_C_QOS.
    pub struct Qos(u32) {
        /// WRR weight.
        WEIGHT: [0..4],
        /// Two prefetch segments.
        MAX_PREFETCH: [8],
        /// Use doorbell engine.
        DB_ENGINE: [9],
        /// Prefetch mode.
        PREFETCH: [10..14],
        /// Empty level threshold.
        THRESHOLD: [16..24],
        /// Doorbells express bytes.
        BYTES: [24],
    }
}

hw::bitfield! {
    /// CNTXT_SCRATCH_0.
    pub struct Scratch(u32) {
        /// Cross-EE success code.
        INTER_RESULT: [0..3],
        /// Generic result.
        RESULT: [5..8],
        /// Flow control state.
        VALUE: [10..13],
        /// USB maximum packet size.
        LARGE_USB: [15],
        /// Base MHI channel.
        MHI: [24..32],
    }
}

hw::bitfield! {
    /// GENERIC_CMD.
    pub struct Generic(u32) {
        /// Opcode.
        OPCODE: [0..5],
        /// Channel.
        CHANNEL: [5..10],
        /// Execution environment.
        EE: [10..14],
        /// Operation-specific selector.
        PARAMS: [24..32],
    }
}

hw::bitfield! {
    /// ERROR_LOG.
    pub struct Log(u32) {
        /// Third parameter.
        ARG3: [0..4],
        /// Second parameter.
        ARG2: [4..8],
        /// First parameter.
        ARG1: [8..12],
        /// Error code.
        CODE: [12..16],
        /// Virtual index.
        INDEX: [19..24],
        /// Scope.
        KIND: [24..28],
        /// Execution environment.
        EE: [28..32],
    }
}

hw::flags! {
    /// CNTXT_TYPE_IRQ.
    pub struct Classes(u32) {
        /// Channel state.
        CHANNEL = 0, "GSI_CH_CTRL";
        /// Event ring state.
        EVENT = 1, "GSI_EV_CTRL";
        /// Error log and generic commands.
        GLOBAL = 2, "GSI_GLOB_EE";
        /// Event ring interrupt.
        IEOB = 3, "GSI_IEOB";
        /// Cross-EE channel.
        INTER_CHANNEL = 4, "GSI_INTER_EE_CH_CTRL";
        /// Cross-EE event.
        INTER_EVENT = 5, "GSI_INTER_EE_EV_CTRL";
        /// Faults.
        GENERAL = 6, "GSI_GENERAL";
    }
}

/// Read a control or aligned pointer register for which all ones is invalid.
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
