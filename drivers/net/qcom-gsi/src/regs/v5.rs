//! GSI 5.x, used by IPA 5.0 and later. linux: reg/gsi_reg-v5.0.c and the
//! downstream gsihal_reg.c rows from GSI_VER_3_0. The firmware interface
//! below 0xc000 keeps the addresses in [`super`]. An execution environment
//! has room for more contexts, so everything above it moved.
hw::regs! {
    /// AP context, doorbell and interrupt windows of the wider layout.
    pub map GSI5 {
        /// Interrupt notification entry point, added with this generation.
        IRAM_PTR_INT_NOTIFY_MCS: u32 = 0x470, unordered;
        /// Cross-EE channel IRQ mask.
        INTER_EE_SRC_CH_IRQ_MSK: u32 = 0xc01c, unordered;
        /// Cross-EE event control IRQ mask.
        INTER_EE_SRC_EV_CH_IRQ_MSK: u32 = 0xc028, unordered;
        /// Channel protocol and state, then length and ring pointers.
        CH_C_CNTXT_0: u32 = 0x14000, array(32,128), unordered;
        /// Ring length and event ring index.
        CH_C_CNTXT_1: u32 = 0x14004, array(32,128), unordered;
        /// Ring base low.
        CH_C_CNTXT_2: u32 = 0x14008, array(32,128), unordered;
        /// Ring base high.
        CH_C_CNTXT_3: u32 = 0x1400c, array(32,128), unordered;
        /// Device read pointer low.
        CH_C_CNTXT_4: u32 = 0x14010, array(32,128), unordered;
        /// Device read pointer high.
        CH_C_CNTXT_5: u32 = 0x14014, array(32,128), unordered;
        /// Doorbell pointer low.
        CH_C_CNTXT_6: u32 = 0x14018, array(32,128), unordered;
        /// Doorbell pointer high.
        CH_C_CNTXT_7: u32 = 0x1401c, array(32,128), unordered;
        /// Channel scheduling and prefetch.
        CH_C_QOS: u32 = 0x14048, array(32,128), unordered;
        /// Channel scratch word 0.
        CH_C_SCRATCH_0: u32 = 0x1404c, array(32,128), unordered;
        /// Channel scratch word 1.
        CH_C_SCRATCH_1: u32 = 0x14050, array(32,128), unordered;
        /// Channel scratch word 2.
        CH_C_SCRATCH_2: u32 = 0x14054, array(32,128), unordered;
        /// Channel scratch word 3.
        CH_C_SCRATCH_3: u32 = 0x14058, array(32,128), unordered;
        /// Event protocol and state.
        EV_CH_E_CNTXT_0: u32 = 0x1c000, array(32,128), unordered;
        /// Ring length in bytes.
        EV_CH_E_CNTXT_1: u32 = 0x1c004, array(32,128), unordered;
        /// Ring base low.
        EV_CH_E_CNTXT_2: u32 = 0x1c008, array(32,128), unordered;
        /// Ring base high.
        EV_CH_E_CNTXT_3: u32 = 0x1c00c, array(32,128), unordered;
        /// Device read pointer low.
        EV_CH_E_CNTXT_4: u32 = 0x1c010, array(32,128), unordered;
        /// Device read pointer high.
        EV_CH_E_CNTXT_5: u32 = 0x1c014, array(32,128), unordered;
        /// Doorbell pointer low.
        EV_CH_E_CNTXT_6: u32 = 0x1c018, array(32,128), unordered;
        /// Doorbell pointer high.
        EV_CH_E_CNTXT_7: u32 = 0x1c01c, array(32,128), unordered;
        /// Interrupt moderation.
        EV_CH_E_CNTXT_8: u32 = 0x1c020, array(32,128), unordered;
        /// MSI vector.
        EV_CH_E_CNTXT_9: u32 = 0x1c024, array(32,128), unordered;
        /// MSI address low.
        EV_CH_E_CNTXT_10: u32 = 0x1c028, array(32,128), unordered;
        /// MSI address high.
        EV_CH_E_CNTXT_11: u32 = 0x1c02c, array(32,128), unordered;
        /// Read pointer update address low.
        EV_CH_E_CNTXT_12: u32 = 0x1c030, array(32,128), unordered;
        /// Read pointer update address high.
        EV_CH_E_CNTXT_13: u32 = 0x1c034, array(32,128), unordered;
        /// Event scratch word zero.
        EV_CH_E_SCRATCH_0: u32 = 0x1c048, array(32,128), unordered;
        /// Event scratch word one.
        EV_CH_E_SCRATCH_1: u32 = 0x1c04c, array(32,128), unordered;
        /// Next transfer descriptor.
        CH_DOORBELL_0: u32 = 0x24000, array(32,8);
        /// Transfer address high.
        CH_DOORBELL_1: u32 = 0x24004, array(32,8), unordered;
        /// Last recycled event descriptor.
        EV_CH_DOORBELL_0: u32 = 0x24800, array(32,8);
        /// Recycled address high.
        EV_CH_DOORBELL_1: u32 = 0x24804, array(32,8), unordered;
        /// Firmware ready.
        GSI_STATUS: u32 = 0x25000, unordered;
        /// Channel command.
        CH_CMD: u32 = 0x25008;
        /// Event ring command.
        EV_CH_CMD: u32 = 0x25010;
        /// Execution environment command.
        GENERIC_CMD: u32 = 0x25018;
        /// Channel limit.
        HW_PARAM_2: u32 = 0x25040, unordered;
        /// Firmware revision.
        GSI_SW_VERSION: u32 = 0x25048, unordered;
        /// Event ring limit.
        HW_PARAM_4: u32 = 0x25050, unordered;
        /// IRQ classes.
        CNTXT_TYPE_IRQ: u32 = 0x25080, unordered;
        /// IRQ class mask.
        CNTXT_TYPE_IRQ_MSK: u32 = 0x25088, unordered;
        /// Channel command completion.
        CNTXT_SRC_CH_IRQ: u32 = 0x25090, unordered;
        /// Channel command mask.
        CNTXT_SRC_CH_IRQ_MSK: u32 = 0x25094, unordered;
        /// Acknowledge channel command.
        CNTXT_SRC_CH_IRQ_CLR: u32 = 0x25098, unordered;
        /// Event command completion.
        CNTXT_SRC_EV_CH_IRQ: u32 = 0x2509c, unordered;
        /// Event command mask.
        CNTXT_SRC_EV_CH_IRQ_MSK: u32 = 0x250a0, unordered;
        /// Acknowledge event command.
        CNTXT_SRC_EV_CH_IRQ_CLR: u32 = 0x250a4, unordered;
        /// Event notification.
        CNTXT_SRC_IEOB_IRQ: u32 = 0x250a8, unordered;
        /// Event interrupt mask.
        CNTXT_SRC_IEOB_IRQ_MSK: u32 = 0x250ac, unordered;
        /// Acknowledge event notification.
        CNTXT_SRC_IEOB_IRQ_CLR: u32 = 0x250b0, unordered;
        /// Global interrupts.
        CNTXT_GLOB_IRQ_STTS: u32 = 0x25200, unordered;
        /// Global interrupt enables.
        CNTXT_GLOB_IRQ_EN: u32 = 0x25204, unordered;
        /// Acknowledge global interrupts.
        CNTXT_GLOB_IRQ_CLR: u32 = 0x25208, unordered;
        /// Engine interrupts.
        CNTXT_GSI_IRQ_STTS: u32 = 0x2520c, unordered;
        /// Engine interrupt enables.
        CNTXT_GSI_IRQ_EN: u32 = 0x25210, unordered;
        /// Acknowledge engine interrupts.
        CNTXT_GSI_IRQ_CLR: u32 = 0x25214, unordered;
        /// Interrupt delivery mode.
        CNTXT_INTSET: u32 = 0x25220, unordered;
        /// Message interrupt address low.
        CNTXT_MSI_BASE_LSB: u32 = 0x25230, unordered;
        /// Message interrupt address high.
        CNTXT_MSI_BASE_MSB: u32 = 0x25234, unordered;
        /// Error context and reason.
        ERROR_LOG: u32 = 0x25240, unordered;
        /// Release error log.
        ERROR_LOG_CLR: u32 = 0x25244, unordered;
        /// Firmware return and USB/MHI parameters.
        CNTXT_SCRATCH_0: u32 = 0x25400, unordered;
    }
}
/// Minimum aperture length.
pub const BYTES: usize = 0x25404;
hw::bitfield! {
    /// CH_C_CNTXT_0.
    pub struct ChannelContext(u32) {
        /// Channel protocol.
        PROTOCOL: [0..7],
        /// Producer direction.
        DIRECTION: [7],
        /// Execution environment.
        EE: [8..12],
        /// Virtual channel.
        ID: [12..20],
        /// Channel state.
        STATE: [20..24],
        /// Entry size in bytes.
        SIZE: [24..32],
    }
}
hw::bitfield! {
    /// CH_C_CNTXT_1.
    pub struct ChannelLength(u32) {
        /// Ring length in bytes.
        LENGTH: [0..24],
        /// Event ring index.
        EVENT: [24..32],
    }
}
hw::bitfield! {
    /// EV_CH_E_CNTXT_0.
    pub struct EventContext(u32) {
        /// Event protocol.
        PROTOCOL: [0..7],
        /// Wired interrupt mode.
        INTERRUPT: [7],
        /// Virtual event.
        ID: [8..16],
        /// Execution environment.
        EE: [16..20],
        /// Event ring state.
        STATE: [20..24],
        /// Entry size in bytes.
        SIZE: [24..32],
    }
}
hw::bitfield! {
    /// GENERIC_CMD.
    pub struct Generic(u32) {
        /// Opcode.
        OPCODE: [0..5],
        /// Channel.
        CHANNEL: [5..13],
        /// Execution environment.
        EE: [13..17],
        /// Operation-specific selector.
        PARAMS: [24..32],
    }
}
/// CH_C_QOS bit taking a channel ahead of the bulk channels.
pub const LOW_LATENCY: u32 = 1 << 25;
