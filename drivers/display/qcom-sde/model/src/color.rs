//! Direct LUT ports and DSPP0 histogram capture.
use super::Display;
use qcom_sde::regs::{
    CTL_FLUSH, HIST_INTR_STATUS, IGC_C0, IGC_OPMODE, PA_HIST_CTRL, PA_HIST_DATA, PA_LUTV,
    PA_LUTV_CTRL, PA_LUTV_SWAP, PA_OPMODE, PGC_C0, PGC_C0_INDEX, PGC_LUT_SWAP, SZ_ADJ_CURVE_P0,
    SZ_ADJ_CURVE_P1,
};

#[derive(Clone, Default)]
pub(super) struct Banks {
    inverse: [Vec<u16>; 3],
    gamma: [Vec<u32>; 3],
    zone: Vec<(u32, u32)>,
    sat_value: u32,
}

impl Banks {
    pub(super) fn write(&mut self, offset: usize, v: u32) {
        if offset == SZ_ADJ_CURVE_P1.offset {
            self.sat_value = v;
        } else if offset == SZ_ADJ_CURVE_P0.offset {
            if v & (1 << 26) != 0 {
                self.zone.clear();
            } else if self.zone.len() < 384 {
                self.zone.push((v, self.sat_value));
            }
        } else if (IGC_C0.offset..IGC_C0.offset + 12).contains(&offset) && v & (1 << 28) == 0 {
            let c = &mut self.inverse[(offset - IGC_C0.offset) / 4];
            if v & (1 << 25) != 0 {
                c.clear();
            }
            if c.len() < 256 {
                c.push((v & 0xfff) as u16);
            }
        } else if (PGC_C0.offset..PGC_LUT_SWAP.offset).contains(&offset) {
            let c = &mut self.gamma[(offset - PGC_C0.offset) / 8];
            if offset % 8 == PGC_C0_INDEX.offset % 8 {
                c.resize(v as usize & 511, 0);
            } else if c.len() < 512 {
                c.push(v);
            }
        }
    }
}

impl Display {
    pub(super) fn latch_color(&mut self) {
        let flush = self.reg(CTL_FLUSH);
        let dspp = flush & (1 << 13) != 0;
        let vlut = flush & (1 << 3) != 0;
        let publish = vlut && self.reg(PA_LUTV_SWAP) & 1 != 0;
        for (&off, &v) in &self.words {
            let update = if off == PA_LUTV_CTRL.offset || off == PA_LUTV_SWAP.offset {
                vlut
            } else if (PA_LUTV.offset..PA_HIST_DATA.offset).contains(&off) {
                publish
            } else if (IGC_OPMODE.offset..=PGC_LUT_SWAP.offset).contains(&off) {
                dspp
            } else {
                true
            };
            if update {
                self.live.insert(off, v);
            }
        }
        if dspp {
            self.displayed.inverse.clone_from(&self.loading.inverse);
            self.displayed.zone.clone_from(&self.loading.zone);
            if self.reg(PGC_LUT_SWAP) & 1 != 0 {
                self.displayed.gamma.clone_from(&self.loading.gamma);
                self.set(PGC_LUT_SWAP, 0);
            }
        }
        if publish {
            self.set(PA_LUTV_SWAP, 0);
        }
    }

    /// Active inverse gamma entries in hardware channel order.
    #[must_use]
    pub fn inverse_gamma(&self) -> &[Vec<u16>; 3] {
        &self.displayed.inverse
    }

    /// Active PGC words in hardware channel order.
    #[must_use]
    pub fn gamma(&self) -> &[Vec<u32>; 3] {
        &self.displayed.gamma
    }

    /// Active six-zone (P0, P1) entries.
    #[must_use]
    pub fn six_zone(&self) -> &[(u32, u32)] {
        &self.displayed.zone
    }

    fn collecting(&self) -> bool {
        let mask = (1 << 20) | (1 << 16);
        self.active(PA_OPMODE) & mask == mask && self.reg(PA_HIST_CTRL) & 1 == 0
    }

    pub(super) fn histogram_done(&mut self) {
        if self.collecting() {
            self.set(HIST_INTR_STATUS, self.reg(HIST_INTR_STATUS) | (1 << 12));
        }
    }

    /// Deliver measured V counters. A locked or disabled unit rejects new data.
    pub fn histogram(&mut self, bins: &[u32; 256]) -> bool {
        if !self.collecting() {
            return false;
        }
        for (i, &value) in bins.iter().enumerate() {
            self.set(PA_HIST_DATA.at(i, 4), value & 0xff_ffff);
        }
        self.histogram_done();
        true
    }
}
