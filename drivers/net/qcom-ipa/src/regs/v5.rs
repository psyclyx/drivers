//! Qualcomm IPA 5.5 registers. Most moved, endpoint numbers have eight bits
//! and per-endpoint bitmaps are banks of 32. The microcontroller mailbox
//! keeps the layout in [`super::uc`].
//! linux: drivers/net/ipa/reg/ipa_reg-v5.5.c and the downstream
//! ipa5.5/ipa_hwio.h.
/// Stride of the endpoint register group.
pub const STRIDE: usize = 0x80;
/// Endpoints this generation can name.
pub const PIPES: u8 = 36;
/// IPA aperture size needed by the AP.
pub const BYTES: usize = 0xc0d0;
hw::regs! {
    /// IPA clocks, resources, statistics, endpoints and AP interrupts.
    pub map IPA5 {
        /// Hardware pipe limits.
        FLAVOR_0: u32 = 0x0, unordered;
        /// Hardware revision.
        IPA_VERSION: u32 = 0x44, unordered;
        /// Fabric behavior.
        COMP_CFG: u32 = 0x48, unordered;
        /// Exception and fragment defaults.
        ROUTE: u32 = 0x54, unordered;
        /// SRAM base and size in units of eight bytes.
        SHARED_MEM_SIZE: u32 = 0x5c, unordered;
        /// Outstanding writes.
        QSB_MAX_WRITES: u32 = 0x70, unordered;
        /// Outstanding reads and beats.
        QSB_MAX_READS: u32 = 0x74, unordered;
        /// Active receive aggregation, one bank per 32 endpoints.
        STATE_AGGR_ACTIVE: u32 = 0x120, array(2,4), unordered;
        /// Invalidate the unified classifier cache.
        FILT_ROUT_CACHE_FLUSH: u32 = 0x404, unordered;
        /// Processing context table.
        LOCAL_PKT_PROC_CNTXT: u32 = 0x478, unordered;
        /// Idle indication.
        IDLE_INDICATION_CFG: u32 = 0x4a8, unordered;
        /// Timestamp shifts.
        QTIME_TIMESTAMP_CFG: u32 = 0x4ac, unordered;
        /// Clock divider.
        TIMERS_XO_CLK_DIV_CFG: u32 = 0x4b0, unordered;
        /// Time bases.
        TIMERS_PULSE_GRAN_CFG: u32 = 0x4b4, unordered;
        /// Transmit groups zero and one.
        SRC_RSRC_GRP_01_RSRC_TYPE: u32 = 0x500, array(5,32), unordered;
        /// Transmit groups two and three.
        SRC_RSRC_GRP_23_RSRC_TYPE: u32 = 0x504, array(5,32), unordered;
        /// Transmit groups four and five.
        SRC_RSRC_GRP_45_RSRC_TYPE: u32 = 0x508, array(5,32), unordered;
        /// Transmit groups six and seven.
        SRC_RSRC_GRP_67_RSRC_TYPE: u32 = 0x50c, array(5,32), unordered;
        /// Receive groups zero and one.
        DST_RSRC_GRP_01_RSRC_TYPE: u32 = 0x600, array(3,32), unordered;
        /// Receive groups two and three.
        DST_RSRC_GRP_23_RSRC_TYPE: u32 = 0x604, array(3,32), unordered;
        /// Receive groups four and five.
        DST_RSRC_GRP_45_RSRC_TYPE: u32 = 0x608, array(3,32), unordered;
        /// Receive groups six and seven.
        DST_RSRC_GRP_67_RSRC_TYPE: u32 = 0x60c, array(3,32), unordered;
        /// End selected aggregates, one bank per 32 endpoints.
        AGGR_FORCE_CLOSE: u32 = 0x6b0, array(2,4), unordered;
        /// Quota table offsets.
        STAT_QUOTA_BASE: u32 = 0x6d0, array(2,4), unordered;
        /// Tethering table offsets.
        STAT_TETHERING_BASE: u32 = 0x6e0, array(2,4), unordered;
        /// Drop counter table offsets.
        STAT_DROP_CNT_BASE: u32 = 0x6f0, array(2,4), unordered;
        /// IPv4 filter counters.
        STAT_FILTER_IPV4_BASE: u32 = 0x700, unordered;
        /// IPv6 filter counters.
        STAT_FILTER_IPV6_BASE: u32 = 0x704, unordered;
        /// IPv4 route counters.
        STAT_ROUTER_IPV4_BASE: u32 = 0x708, unordered;
        /// IPv6 route counters.
        STAT_ROUTER_IPV6_BASE: u32 = 0x70c, unordered;
        /// AP quota enables, one bank per 32 endpoints.
        STAT_QUOTA_MASK: u32 = 0x710, array(2,8), unordered;
        /// AP tethering enables, one bank per 32 endpoints.
        STAT_TETHERING_MASK: u32 = 0x750, array(2,8), unordered;
        /// AP drop counter enables, one bank per 32 endpoints.
        STAT_DROP_CNT_MASK: u32 = 0x790, array(2,8), unordered;
        /// Coalescing rules.
        COAL_MASTER_CFG: u32 = 0x914, unordered;
        /// Producer delay.
        ENDP_INIT_CTRL: u32 = 0x1000, array(36,128), unordered;
        /// Secondary producer delay.
        ENDP_INIT_CTRL_SCND: u32 = 0x1004, array(36,128), unordered;
        /// Fragmentation and checksum.
        ENDP_INIT_CFG: u32 = 0x1008, array(36,128), unordered;
        /// Translation direction.
        ENDP_INIT_NAT: u32 = 0x100c, array(36,128), unordered;
        /// Packet template.
        ENDP_INIT_HDR: u32 = 0x1010, array(36,128), unordered;
        /// Header offsets and padding.
        ENDP_INIT_HDR_EXT: u32 = 0x1014, array(36,128), unordered;
        /// Receive metadata mask.
        ENDP_INIT_HDR_METADATA_MASK: u32 = 0x1018, array(36,128), unordered;
        /// Producer metadata.
        ENDP_INIT_HDR_METADATA: u32 = 0x101c, array(36,128), unordered;
        /// Packet mode and DMA target.
        ENDP_INIT_MODE: u32 = 0x1020, array(36,128), unordered;
        /// Aggregation or deaggregation.
        ENDP_INIT_AGGR: u32 = 0x1024, array(36,128), unordered;
        /// Drop blocked packets.
        ENDP_INIT_HOL_BLOCK_EN: u32 = 0x102c, array(36,128), unordered;
        /// Head-of-line timer.
        ENDP_INIT_HOL_BLOCK_TIMER: u32 = 0x1030, array(36,128), unordered;
        /// Deaggregation header.
        ENDP_INIT_DEAGGR: u32 = 0x1034, array(36,128), unordered;
        /// Resource group.
        ENDP_INIT_RSRC_GRP: u32 = 0x1038, array(36,128), unordered;
        /// Sequencer.
        ENDP_INIT_SEQ: u32 = 0x103c, array(36,128), unordered;
        /// Status delivery.
        ENDP_STATUS: u32 = 0x1040, array(36,128), unordered;
        /// Per-filter tuple selection.
        ENDP_FILTER_CACHE_CFG: u32 = 0x105c, array(36,128), unordered;
        /// Per-route tuple selection.
        ENDP_ROUTER_CACHE_CFG: u32 = 0x1060, array(36,128), unordered;
        /// Consumer transmitter and traffic shaping.
        ENDP_INIT_PROD_CFG: u32 = 0x106c, array(36,128), unordered;
        /// AP interrupt status.
        IPA_IRQ_STTS: u32 = 0xc008, unordered;
        /// AP enable mask.
        IPA_IRQ_EN: u32 = 0xc00c, unordered;
        /// Write one to acknowledge.
        IPA_IRQ_CLR: u32 = 0xc010, unordered;
        /// Notify IPA microcontroller.
        IPA_IRQ_UC: u32 = 0xc01c;
        /// Suspended endpoint activity, one bank per 32 endpoints.
        IRQ_SUSPEND_INFO: u32 = 0xc030, array(2,4), unordered;
        /// Endpoint wake enables.
        IRQ_SUSPEND_EN: u32 = 0xc050, array(2,4), unordered;
        /// Clear endpoint activity.
        IRQ_SUSPEND_CLR: u32 = 0xc070, array(2,4), unordered;
        /// Endpoint packet drops, one bank per 32 endpoints.
        HOLB_DROP_IRQ_INFO: u32 = 0xc090, array(2,4), unordered;
        /// Endpoint drop enables.
        HOLB_DROP_IRQ_EN: u32 = 0xc0b0, array(2,4), unordered;
        /// Clear endpoint drops.
        HOLB_DROP_IRQ_CLR: u32 = 0xc0c0, array(2,4), unordered;
    }
}
hw::bitfield! {
    /// Pipe counts reported by FLAVOR_0.
    pub struct Flavor(u32) {
        /// Total.
        TOTAL: [0..8],
        /// Number of pipes toward IPA.
        TX: [8..16],
        /// Number of pipes away from IPA.
        RX: [16..24],
        /// First pipe away from IPA.
        BASE: [24..32],
    }
}
hw::bitfield! {
    /// ROUTE register.
    pub struct Defaults(u32) {
        /// Default destination.
        EXCEPTION: [0..8],
        /// Fragment destination.
        FRAGMENT: [8..16],
        /// Header index.
        OFFSET: [16..26],
        /// Use system header.
        TABLE: [26],
        /// Retain header.
        RETAIN: [27],
        /// Disable routing.
        DISABLED: [28],
    }
}
/// COAL_MASTER_CFG: merge IPv4 segments whatever their identification.
pub const COAL_IGNORE_ID: u32 = 1 << 2;
/// FILT_ROUT_CACHE_FLUSH: router bit zero, filter bit four.
pub const FLUSH: u32 = 0x11;
