//! `CP_PROTECT`: which registers packets may touch, as the driver
//! programmed it.

use adreno::regs::{CpProtect, CpProtectCntl};

/// The enabled spans.
pub(crate) struct Protection {
    pub(crate) cntl: CpProtectCntl,
    pub(crate) spans: [CpProtect; 32],
}

impl Protection {
    pub(crate) fn enabled(&self) -> bool {
        self.cntl.is_set(CpProtectCntl::ACCESS_PROT_EN) && self.spans.iter().any(|s| s.0 != 0)
    }
    /// Is this access refused? Overlapping spans add up.
    pub(crate) fn refuses(&self, reg: u32, write: bool) -> bool {
        self.enabled()
            && self.spans.iter().enumerate().any(|(i, span)| {
                let base = span.get(CpProtect::BASE_ADDR);
                let endless = i == 31 && self.cntl.is_set(CpProtectCntl::LAST_SPAN_INF_RANGE);
                span.0 != 0
                    && reg >= base
                    && (endless || reg <= base + span.get(CpProtect::MASK_LEN))
                    && (write || span.is_set(CpProtect::READ))
            })
    }
}
