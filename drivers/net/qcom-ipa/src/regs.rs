//! Qualcomm IPA 4.11 and AP execution environment registers.
//! linux: drivers/net/ipa/reg/ipa_reg-v4.11.c and
//! ipa_v3/ipahal/ipahal_reg.c. Map the IPA register window and
//! local SRAM independently.
use crate::{Error, Result};
use hw::{Mmio, Reg};
pub mod v5;
/// Stride of the endpoint register group.
pub const STRIDE: usize = 0x70;
/// IPA aperture size needed by the AP.
pub const BYTES: usize = 0x4048;
hw::regs! {
    /// IPA clocks, resources, statistics, endpoints and AP interrupts.
    pub map IPA {
        /// Hardware revision.
        IPA_VERSION: u32 = 0x34, unordered;
        /// Fabric behavior.
        COMP_CFG: u32 = 0x3c, unordered;
        /// Clock gates.
        CLKON_CFG: u32 = 0x44, unordered;
        /// Exception and fragment defaults.
        ROUTE: u32 = 0x48, unordered;
        /// SRAM base and size in units of eight bytes.
        SHARED_MEM_SIZE: u32 = 0x54, unordered;
        /// Outstanding writes.
        QSB_MAX_WRITES: u32 = 0x74, unordered;
        /// Outstanding reads and beats.
        QSB_MAX_READS: u32 = 0x78, unordered;
        /// Coalescing transmitter status.
        STATE_TX_WRAPPER: u32 = 0x90, unordered;
        /// Active receive aggregation.
        STATE_AGGR_ACTIVE: u32 = 0xb4, unordered;
        /// Invalidate classifier caches.
        FILT_ROUT_HASH_FLUSH: u32 = 0x14c, unordered;
        /// Processing context table.
        LOCAL_PKT_PROC_CNTXT: u32 = 0x1e8, unordered;
        /// End selected aggregates.
        AGGR_FORCE_CLOSE: u32 = 0x1ec, unordered;
        /// DMA behavior.
        IPA_TX_CFG: u32 = 0x1fc, unordered;
        /// Hardware pipe limits.
        FLAVOR_0: u32 = 0x210, unordered;
        /// Idle indication.
        IDLE_INDICATION_CFG: u32 = 0x240, unordered;
        /// Timestamp shifts.
        QTIME_TIMESTAMP_CFG: u32 = 0x24c, unordered;
        /// Clock divider.
        TIMERS_XO_CLK_DIV_CFG: u32 = 0x250, unordered;
        /// Time bases.
        TIMERS_PULSE_GRAN_CFG: u32 = 0x254, unordered;
        /// Transmit groups zero and one.
        SRC_RSRC_GRP_01_RSRC_TYPE: u32 = 0x400, array(5,32), unordered;
        /// Transmit groups two and three.
        SRC_RSRC_GRP_23_RSRC_TYPE: u32 = 0x404, array(5,32), unordered;
        /// Receive groups zero and one.
        DST_RSRC_GRP_01_RSRC_TYPE: u32 = 0x500, array(2,32), unordered;
        /// Receive groups two and three.
        DST_RSRC_GRP_23_RSRC_TYPE: u32 = 0x504, array(2,32), unordered;
        /// Quota table offsets.
        STAT_QUOTA_BASE: u32 = 0x700, array(2,4), unordered;
        /// Quota enables.
        STAT_QUOTA_MASK: u32 = 0x708, array(2,4), unordered;
        /// Tethering table offsets.
        STAT_TETHERING_BASE: u32 = 0x710, array(2,4), unordered;
        /// Tethering enables.
        STAT_TETHERING_MASK: u32 = 0x718, array(2,4), unordered;
        /// IPv4 filter counters.
        STAT_FILTER_IPV4_BASE: u32 = 0x720, unordered;
        /// IPv6 filter counters.
        STAT_FILTER_IPV6_BASE: u32 = 0x724, unordered;
        /// IPv4 route counters.
        STAT_ROUTER_IPV4_BASE: u32 = 0x728, unordered;
        /// IPv6 route counters.
        STAT_ROUTER_IPV6_BASE: u32 = 0x72c, unordered;
        /// Drop counter table offsets.
        STAT_DROP_CNT_BASE: u32 = 0x750, array(2,4), unordered;
        /// Drop counter enables.
        STAT_DROP_CNT_MASK: u32 = 0x758, array(2,4), unordered;
        /// Producer delay.
        ENDP_INIT_CTRL: u32 = 0x800, array(32,112), unordered;
        /// Secondary producer delay.
        ENDP_INIT_CTRL_SCND: u32 = 0x804, array(32,112), unordered;
        /// Fragmentation and checksum.
        ENDP_INIT_CFG: u32 = 0x808, array(32,112), unordered;
        /// Translation direction.
        ENDP_INIT_NAT: u32 = 0x80c, array(32,112), unordered;
        /// Packet template.
        ENDP_INIT_HDR: u32 = 0x810, array(32,112), unordered;
        /// Header offsets and padding.
        ENDP_INIT_HDR_EXT: u32 = 0x814, array(32,112), unordered;
        /// Receive metadata mask.
        ENDP_INIT_HDR_METADATA_MASK: u32 = 0x818, array(32,112), unordered;
        /// Producer metadata.
        ENDP_INIT_HDR_METADATA: u32 = 0x81c, array(32,112), unordered;
        /// Packet mode and DMA target.
        ENDP_INIT_MODE: u32 = 0x820, array(32,112), unordered;
        /// Aggregation or deaggregation.
        ENDP_INIT_AGGR: u32 = 0x824, array(32,112), unordered;
        /// Drop blocked packets.
        ENDP_INIT_HOL_BLOCK_EN: u32 = 0x82c, array(32,112), unordered;
        /// Head-of-line timer.
        ENDP_INIT_HOL_BLOCK_TIMER: u32 = 0x830, array(32,112), unordered;
        /// Deaggregation header.
        ENDP_INIT_DEAGGR: u32 = 0x834, array(32,112), unordered;
        /// Resource group.
        ENDP_INIT_RSRC_GRP: u32 = 0x838, array(32,112), unordered;
        /// Sequencer.
        ENDP_INIT_SEQ: u32 = 0x83c, array(32,112), unordered;
        /// Status delivery.
        ENDP_STATUS: u32 = 0x840, array(32,112), unordered;
        /// Per-filter and per-route tuple selection.
        ENDP_FILTER_ROUTER_HSH_CFG: u32 = 0x85c, array(32,112), unordered;
        /// Producer delay readback.
        ENDP_INIT_CTRL_STATUS: u32 = 0x864, array(32,112), unordered;
        /// AP interrupt status.
        IPA_IRQ_STTS: u32 = 0x4008, unordered;
        /// AP enable mask.
        IPA_IRQ_EN: u32 = 0x400c, unordered;
        /// Write one to acknowledge.
        IPA_IRQ_CLR: u32 = 0x4010, unordered;
        /// Notify IPA microcontroller.
        IPA_IRQ_UC: u32 = 0x401c;
        /// Suspended endpoint activity.
        IRQ_SUSPEND_INFO: u32 = 0x4030, unordered;
        /// Endpoint wake enables.
        IRQ_SUSPEND_EN: u32 = 0x4034, unordered;
        /// Clear endpoint activity.
        IRQ_SUSPEND_CLR: u32 = 0x4038, unordered;
        /// Endpoint packet drops.
        HOLB_DROP_IRQ_INFO: u32 = 0x403c, unordered;
        /// Endpoint drop enables.
        HOLB_DROP_IRQ_EN: u32 = 0x4040, unordered;
        /// Clear endpoint drops.
        HOLB_DROP_IRQ_CLR: u32 = 0x4044, unordered;
    }
}

/// Microcontroller shared area, relative to its SRAM partition.
pub mod uc {
    hw::regs! {
        /// Microcontroller interface 0x2000.
        pub map UC {
            /// AP command.
            COMMAND: u8 = 0x0, unordered;
            /// Command argument low.
            PARAMETER: u32 = 0x4, unordered;
            /// Command argument high.
            PARAMETER_HI: u32 = 0x8, unordered;
            /// Response opcode.
            RESPONSE: u8 = 0xc, unordered;
            /// Response parameter.
            REPLY: u32 = 0x10, unordered;
            /// Event opcode.
            EVENT: u8 = 0x14, unordered;
            /// Event parameter.
            DATA: u32 = 0x18, unordered;
            /// First system bus fault address.
            ADDRESS: u32 = 0x1c, unordered;
            /// Microcontroller state.
            HW_STATE: u8 = 0x20, unordered;
            /// Hardware warning count.
            WARNINGS: u8 = 0x21, unordered;
            /// Interface revision.
            VERSION: u16 = 0x24, unordered;
        }
    }
}
hw::flags! {
    /// AP interrupt sources.
    pub struct Causes(u32) {
        /// Bus access failure.
        SNOC = 0, "IPA_IRQ_BAD_SNOC_ACCESS";
        /// Microcontroller event.
        EVENT = 2, "IPA_IRQ_UC_0";
        /// Microcontroller response.
        RESPONSE = 3, "IPA_IRQ_UC_1";
        /// Receive path error.
        RX = 9, "IPA_IRQ_RX_ERR";
        /// Deaggregation error.
        DEAGG = 10, "IPA_IRQ_DEAGGR_ERR";
        /// Transmit path error.
        TX = 11, "IPA_IRQ_TX_ERR";
        /// Processing error.
        PROCESS = 13, "IPA_IRQ_PROC_ERR";
        /// Suspended endpoint activity.
        SUSPEND = 14, "IPA_IRQ_TX_SUSPEND";
        /// Head-of-line drop.
        DROP = 15, "IPA_IRQ_TX_HOLB_DROP";
        /// GSI idle.
        IDLE = 16, "IPA_IRQ_BAM_GSI_IDLE";
        /// Descriptor length.
        LENGTH = 26, "IPA_IRQ_TLV_LEN_MIN_DSM";
        /// IP packet too large.
        SIZE = 27, "IPA_IRQ_DRBIP_PKT_EXCEED_MAX_SIZE_EN";
        /// Data sector configuration.
        SECTOR = 28, "IPA_IRQ_DRBIP_DATA_SCTR_CFG_ERROR_EN";
        /// Recoverable error, reported from IPA 5.5.
        NON_FATAL = 30, "IPA_IRQ_ERROR_NON_FATAL";
        /// Fatal error, reported from IPA 5.5 in place of the unit causes.
        FATAL = 31, "IPA_IRQ_ERROR_FATAL";
    }
}

hw::bitfield! {
 /// IPA_STATE_TX_WRAPPER from IPA HW v4.7 onward.
 pub struct Wrapper(u32) {
 /// Open frames in the coalescing engine.
 OPEN:[28..32],
 }
}
hw::bitfield! {
    /// Pipe counts reported by FLAVOR_0.
    pub struct Flavor(u32) {
        /// Total.
        TOTAL: [0..5],
        /// Number of pipes toward IPA.
        TX: [8..13],
        /// Number of pipes away from IPA.
        RX: [16..21],
        /// First pipe away from IPA.
        BASE: [24..28],
    }
}

hw::bitfield! {
    /// ROUTE register.
    pub struct Defaults(u32) {
        /// Disable routing.
        DISABLED: [0],
        /// Default destination.
        EXCEPTION: [1..6],
        /// Use system header.
        TABLE: [6],
        /// Header index.
        OFFSET: [7..17],
        /// Fragment destination.
        FRAGMENT: [17..22],
        /// Retain header.
        RETAIN: [24],
    }
}

hw::bitfield! {
    /// Header configuration.
    pub struct Header(u32) {
        /// Header bytes.
        LENGTH: [0..6],
        /// Use metadata.
        META: [6],
        /// Metadata offset.
        META_OFFSET: [7..13],
        /// Constant length.
        ADDITIONAL: [13..19],
        /// Include packet size.
        SIZE: [19],
        /// Size offset.
        SIZE_OFFSET: [20..26],
        /// Count deaggregation header.
        DEAGG: [27],
        /// Header length extension.
        HIGH: [28..30],
        /// Metadata offset extension.
        META_HIGH: [30..32],
    }
}

hw::bitfield! {
    /// Additional header configuration.
    pub struct Extension(u32) {
        /// Big endian.
        BIG: [0],
        /// Length or padding enabled.
        VALID: [1],
        /// Report length.
        LENGTH: [2],
        /// Count padding.
        INCLUDE: [3],
        /// Length or pad offset.
        OFFSET: [4..10],
        /// Alignment exponent.
        ALIGN: [10..14],
        /// Length or pad offset extension.
        HIGH: [16..18],
        /// Size offset extension.
        SIZE_HIGH: [18..20],
        /// Constant length extension.
        ADDITIONAL_HIGH: [20..22],
    }
}

hw::bitfield! {
    /// Aggregation parameters.
    pub struct Aggr(u32) {
        /// Mode.
        ENABLE: [0..2],
        /// Packet format.
        TYPE: [2..5],
        /// Kilobyte limit.
        LIMIT: [5..11],
        /// Timeout.
        TICKS: [12..17],
        /// Frame limit.
        PACKETS: [17..23],
        /// Close at end of frame.
        EOF: [23],
        /// Force close.
        CLOSE: [24],
        /// Close before exceeding byte limit.
        HARD: [26],
        /// Use one millisecond periods.
        PULSE: [27],
    }
}

#[inline]
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    let value = m.read(reg);
    if value == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(value)
    }
}
