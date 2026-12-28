//! The registers the model reacts to, by hardware generation.
use hw::Reg;
use qcom_ipa::{
    Version,
    regs::{self, v5},
};
macro_rules! rows {
    ($($field:ident = $name:ident)+) => {
        #[derive(Clone, Copy, Debug)]
        pub(crate) struct Row {
            pub(crate) stride: usize,
            pub(crate) banks: usize,
            pub(crate) core: usize,
            pub(crate) dma: usize,
            $(pub(crate) $field: Reg<u32>,)+
        }
        impl Row {
            pub(crate) const fn new(version: Version) -> Self {
                match version {
                    Version::V4_11 => Self {
                        stride: regs::STRIDE,
                        banks: 1,
                        core: regs::BYTES,
                        dma: qcom_gsi::regs::BYTES,
                        $($field: regs::$name,)+
                    },
                    Version::V5_5 => Self {
                        stride: v5::STRIDE,
                        banks: 2,
                        core: v5::BYTES,
                        dma: qcom_gsi::regs::v5::BYTES,
                        $($field: v5::$name,)+
                    },
                }
            }
        }
    };
}
rows! {
    revision = IPA_VERSION
    flavor = FLAVOR_0
    shared = SHARED_MEM_SIZE
    status = IPA_IRQ_STTS
    enable = IPA_IRQ_EN
    ack = IPA_IRQ_CLR
    doorbell = IPA_IRQ_UC
    wake = IRQ_SUSPEND_INFO
    wake_en = IRQ_SUSPEND_EN
    wake_clr = IRQ_SUSPEND_CLR
    drop = HOLB_DROP_IRQ_INFO
    drop_en = HOLB_DROP_IRQ_EN
    drop_clr = HOLB_DROP_IRQ_CLR
    active = STATE_AGGR_ACTIVE
    close = AGGR_FORCE_CLOSE
    mode = ENDP_INIT_MODE
    records = ENDP_STATUS
    header = ENDP_INIT_HDR
    extension = ENDP_INIT_HDR_EXT
    metadata = ENDP_INIT_HDR_METADATA
}
impl Row {
    pub(crate) const fn endpoint(self, reg: Reg<u32>, id: usize) -> Reg<u32> {
        reg.at(id, self.stride)
    }
    /// Word of a bitmap register that an access names.
    pub(crate) fn bank(self, reg: Reg<u32>, at: Reg<u32>) -> Option<usize> {
        (0..self.banks).find(|&i| reg.at(i, 4) == at)
    }
}
