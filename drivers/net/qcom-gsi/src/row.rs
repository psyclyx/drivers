//! Register placement and context encoding by hardware generation. The
//! commands, states, descriptors and events are the same on both.
use crate::{
    Remote,
    regs::{self, ChannelContext, EventContext, v5},
};
use hw::{Mmio, Reg};
/// GSI register generation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Version {
    /// GSI 2.11, with IPA 4.11.
    #[default]
    V2_11,
    /// The layout Linux calls gsi_regs_v5_0, with IPA 5.0 to 5.5.
    V5,
}
macro_rules! rows {
    ($($field:ident = $name:ident;)+) => {
        /// Registers whose address depends on the generation.
        #[derive(Debug)]
        pub(crate) struct Row {
            pub(crate) version: Version,
            pub(crate) event_limit: Reg<u32>,
            $(pub(crate) $field: Reg<u32>,)+
        }
        static V2_11: Row = Row {
            version: Version::V2_11,
            event_limit: regs::HW_PARAM_2,
            $($field: regs::$name,)+
        };
        static V5: Row = Row {
            version: Version::V5,
            event_limit: v5::HW_PARAM_4,
            $($field: v5::$name,)+
        };
    };
}
rows! {
    ch = CH_C_CNTXT_0;
    ch_qos = CH_C_QOS;
    ch_scratch = CH_C_SCRATCH_0;
    ch_db = CH_DOORBELL_0;
    ev = EV_CH_E_CNTXT_0;
    ev_scratch = EV_CH_E_SCRATCH_0;
    ev_db = EV_CH_DOORBELL_0;
    status = GSI_STATUS;
    ch_cmd = CH_CMD;
    ev_cmd = EV_CH_CMD;
    generic = GENERIC_CMD;
    limits = HW_PARAM_2;
    firmware = GSI_SW_VERSION;
    classes = CNTXT_TYPE_IRQ;
    classes_msk = CNTXT_TYPE_IRQ_MSK;
    ch_irq = CNTXT_SRC_CH_IRQ;
    ch_msk = CNTXT_SRC_CH_IRQ_MSK;
    ch_clr = CNTXT_SRC_CH_IRQ_CLR;
    ev_irq = CNTXT_SRC_EV_CH_IRQ;
    ev_msk = CNTXT_SRC_EV_CH_IRQ_MSK;
    ev_clr = CNTXT_SRC_EV_CH_IRQ_CLR;
    ieob = CNTXT_SRC_IEOB_IRQ;
    ieob_msk = CNTXT_SRC_IEOB_IRQ_MSK;
    ieob_clr = CNTXT_SRC_IEOB_IRQ_CLR;
    inter_ch_msk = INTER_EE_SRC_CH_IRQ_MSK;
    inter_ev_msk = INTER_EE_SRC_EV_CH_IRQ_MSK;
    glob = CNTXT_GLOB_IRQ_STTS;
    glob_en = CNTXT_GLOB_IRQ_EN;
    glob_clr = CNTXT_GLOB_IRQ_CLR;
    engine = CNTXT_GSI_IRQ_STTS;
    engine_en = CNTXT_GSI_IRQ_EN;
    engine_clr = CNTXT_GSI_IRQ_CLR;
    intset = CNTXT_INTSET;
    log = ERROR_LOG;
    log_clr = ERROR_LOG_CLR;
    scratch = CNTXT_SCRATCH_0;
}
impl Version {
    pub(crate) const fn row(self) -> &'static Row {
        match self {
            Self::V2_11 => &V2_11,
            Self::V5 => &V5,
        }
    }
    /// Minimum GSI aperture length.
    pub const fn aperture(self) -> usize {
        match self {
            Self::V2_11 => regs::BYTES,
            Self::V5 => v5::BYTES,
        }
    }
    /// CH_C_CNTXT_0 and CH_C_CNTXT_1 from the 2.11 fields.
    pub(crate) const fn channel(self, c: ChannelContext, len: u32) -> [u32; 2] {
        use v5::{ChannelContext as C, ChannelLength as L};
        match self {
            Self::V2_11 => [c.0, len],
            Self::V5 => [
                C(0).with(
                    C::PROTOCOL,
                    c.get(ChannelContext::PROTOCOL) | c.get(ChannelContext::MSB) << 3,
                )
                .with(C::DIRECTION, c.get(ChannelContext::DIRECTION))
                .with(C::SIZE, c.get(ChannelContext::SIZE))
                .0,
                L(0).with(L::LENGTH, len)
                    .with(L::EVENT, c.get(ChannelContext::EVENT))
                    .0,
            ],
        }
    }
    /// EV_CH_E_CNTXT_0 from the 2.11 fields.
    pub(crate) const fn event(self, e: EventContext) -> u32 {
        use v5::EventContext as E;
        match self {
            Self::V2_11 => e.0,
            Self::V5 => {
                E(0).with(E::PROTOCOL, e.get(EventContext::PROTOCOL))
                    .with(E::INTERRUPT, e.get(EventContext::INTERRUPT))
                    .with(E::SIZE, e.get(EventContext::SIZE))
                    .0
            }
        }
    }
    /// GENERIC_CMD for a request [`Remote::encode`] accepts.
    pub(crate) fn generic(self, r: Remote) -> Option<u32> {
        use v5::Generic as G;
        let word = r.encode()?;
        Some(match self {
            Self::V2_11 => word,
            Self::V5 => {
                G(0).with(G::OPCODE, r.op as u32)
                    .with(G::CHANNEL, u32::from(r.channel))
                    .with(G::EE, u32::from(r.ee))
                    .with(G::PARAMS, u32::from(r.secondary))
                    .0
            }
        })
    }
    /// Firmware interface additions, after the common entry points.
    pub(crate) fn prepare(self, m: &impl Mmio) {
        if self == Self::V5 {
            m.write(v5::IRAM_PTR_INT_NOTIFY_MCS, 19);
        }
    }
    /// The wired interrupt uses no message address.
    pub(crate) fn wired(self, m: &impl Mmio) {
        if self == Self::V5 {
            m.write(v5::CNTXT_MSI_BASE_LSB, 0);
            m.write(v5::CNTXT_MSI_BASE_MSB, 0);
        }
    }
}
