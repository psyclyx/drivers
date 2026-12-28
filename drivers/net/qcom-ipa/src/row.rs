//! Register placement and field encoding by hardware generation. Endpoint
//! words, aggregation, commands and the microcontroller mailbox are the same.
use crate::{
    Invalid, Result,
    regs::{self, v5},
};
use hw::{Mmio, Reg};
/// IPA register generation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Version {
    /// IPA 4.11, with GSI 2.11.
    #[default]
    V4_11,
    /// IPA 5.5, with GSI 5.x.
    V5_5,
}
macro_rules! rows {
    ($($name:ident)+) => {
        /// Registers whose address depends on the generation.
        #[derive(Debug)]
        #[allow(non_snake_case, reason = "fields carry the register names")]
        pub(crate) struct Row {
            /// Endpoint register stride.
            pub(crate) stride: usize,
            /// Endpoint bitmap words.
            pub(crate) banks: usize,
            $(pub(crate) $name: Reg<u32>,)+
        }
        static V4_11: Row = Row {
            stride: regs::STRIDE,
            banks: 1,
            $($name: regs::$name,)+
        };
        static V5_5: Row = Row {
            stride: v5::STRIDE,
            banks: 2,
            $($name: v5::$name,)+
        };
    };
}
rows! {
    IPA_VERSION COMP_CFG FLAVOR_0 ROUTE SHARED_MEM_SIZE QSB_MAX_WRITES QSB_MAX_READS
    STATE_AGGR_ACTIVE AGGR_FORCE_CLOSE LOCAL_PKT_PROC_CNTXT IDLE_INDICATION_CFG
    QTIME_TIMESTAMP_CFG TIMERS_XO_CLK_DIV_CFG TIMERS_PULSE_GRAN_CFG
    SRC_RSRC_GRP_01_RSRC_TYPE DST_RSRC_GRP_01_RSRC_TYPE
    STAT_QUOTA_BASE STAT_QUOTA_MASK STAT_TETHERING_BASE STAT_TETHERING_MASK
    STAT_FILTER_IPV4_BASE STAT_FILTER_IPV6_BASE STAT_ROUTER_IPV4_BASE STAT_ROUTER_IPV6_BASE
    STAT_DROP_CNT_BASE STAT_DROP_CNT_MASK
    ENDP_INIT_CTRL ENDP_INIT_CTRL_SCND ENDP_INIT_CFG ENDP_INIT_NAT ENDP_INIT_HDR
    ENDP_INIT_HDR_EXT ENDP_INIT_HDR_METADATA_MASK ENDP_INIT_HDR_METADATA ENDP_INIT_MODE
    ENDP_INIT_AGGR ENDP_INIT_HOL_BLOCK_EN ENDP_INIT_HOL_BLOCK_TIMER ENDP_INIT_DEAGGR
    ENDP_INIT_RSRC_GRP ENDP_INIT_SEQ ENDP_STATUS
    IPA_IRQ_STTS IPA_IRQ_EN IPA_IRQ_CLR IPA_IRQ_UC
    IRQ_SUSPEND_INFO IRQ_SUSPEND_EN IRQ_SUSPEND_CLR
    HOLB_DROP_IRQ_INFO HOLB_DROP_IRQ_EN HOLB_DROP_IRQ_CLR
}
impl Row {
    /// One register of the endpoint group.
    pub(crate) const fn endpoint(&self, reg: Reg<u32>, id: u8) -> Reg<u32> {
        reg.at(id as usize, self.stride)
    }
    /// Read a bitmap covering every endpoint.
    pub(crate) fn bitmap(&self, m: &impl Mmio, reg: Reg<u32>) -> Result<u64> {
        let mut mask = 0;
        for bank in 0..self.banks {
            mask |= u64::from(regs::read(m, reg.at(bank, 4))?) << (32 * bank);
        }
        Ok(mask)
    }
    /// Write a bitmap covering every endpoint.
    pub(crate) fn set(&self, m: &impl Mmio, reg: Reg<u32>, mask: u64) {
        for bank in 0..self.banks {
            m.write(reg.at(bank, 4), (mask >> (32 * bank)) as u32);
        }
    }
}
impl Version {
    pub(crate) const fn row(self) -> &'static Row {
        match self {
            Self::V4_11 => &V4_11,
            Self::V5_5 => &V5_5,
        }
    }
    /// Minimum IPA register aperture length.
    pub const fn aperture(self) -> usize {
        match self {
            Self::V4_11 => regs::BYTES,
            Self::V5_5 => v5::BYTES,
        }
    }
    /// The GSI register row in the same block.
    pub const fn gsi(self) -> qcom_gsi::Version {
        match self {
            Self::V4_11 => qcom_gsi::Version::V2_11,
            Self::V5_5 => qcom_gsi::Version::V5,
        }
    }
    /// Endpoint numbers this generation can name.
    pub const fn endpoints(self) -> u8 {
        match self {
            Self::V4_11 => 32,
            Self::V5_5 => v5::PIPES,
        }
    }
    /// Resource groups an endpoint can use.
    pub(crate) const fn groups(self) -> u8 {
        match self {
            Self::V4_11 => 3,
            Self::V5_5 => 7,
        }
    }
    /// Largest tag a status returns.
    pub(crate) const fn tag(self, tag: u64) -> Result<u64> {
        let limit = match self {
            Self::V4_11 => ipa::MAX_TAG,
            Self::V5_5 => ipa::status::v5::MAX_TAG,
        };
        if tag > limit {
            Err(crate::Error::Invalid(Invalid::Target))
        } else {
            Ok(tag)
        }
    }
}
