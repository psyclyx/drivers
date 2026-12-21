//! Lane-local sequences from `csiphy_2ph_v1_2_5_reg`, its combo
//! variant and `csiphy_3ph_v1_2_5_reg`. Analogue and digital registers
//! are addressed by the same bank number with different strides.

use crate::{Band, Plan, regs as r};
use core::time::Duration;
use hw::{Mmio, Reg, Sleep, wait::delay};

struct Bank<'a, M> {
    regs: &'a M,
    n: usize,
}
impl<M: Mmio> Bank<'_, M> {
    #[inline]
    fn digital(&self, reg: Reg<u32>, v: u8) {
        self.regs.write(reg.at(self.n, 0x100), u32::from(v));
    }
    #[inline]
    fn analog(&self, reg: Reg<u32>, v: u8) {
        self.regs.write(reg.at(self.n, 0x80), u32::from(v));
    }

    fn pair(&self, split: bool, count: u8) {
        let dedicated = self.n == 7;
        let secondary = split && self.n == 6;
        self.digital(r::LANE_CFG12, 0);
        self.analog(r::ANA_CFG1, 0);
        self.analog(r::ANA_CFG4, 0);
        self.analog(r::ANA_CFG0, 0x0f);
        self.analog(r::ANA_CFG2, 6);
        self.analog(r::ANA_CFG1, 7);
        self.digital(r::LANE_CFG11, 1);
        self.digital(r::LANE_CFG13, 0x0f);
        self.digital(r::LANE_CFG4, 0x50);
        self.digital(r::LANE_CFG7, 0x0a);
        self.digital(r::LANE_CFG5, 0x60);
        match (split, self.n) {
            (_, 7) => self.digital(r::LANE_CFG10, 4),
            (true, 4) => self.digital(r::LANE_CFG10, 0x0a),
            (true, 6) => self.digital(r::LANE_CFG10, 0x0e),
            (false, _) => self.digital(r::LANE_CFG10, 0),
            _ => {}
        }
        self.digital(r::LANE_CFG15, 0xb8);
        self.digital(
            r::LANE_CFG0,
            if dedicated || secondary { 0x80 } else { 0x91 },
        );
        self.digital(r::LANE_CFG1, 0x0c);
        self.digital(r::LANE_CFG8, 0);
        self.digital(r::LANE_CFG2, count);
        if dedicated || secondary {
            self.digital(r::LANE_CFG3, 0xff);
        }
        self.digital(r::LANE_CFG4, 0x52);
        self.digital(r::LANE_CFG14, if dedicated { 0x1f } else { 0xfe });
        self.regs.write(r::CMN_CTRL0, if split { 0 } else { 2 });
    }

    fn trio_settle(&self, count: u16) {
        let [low, high] = count.to_le_bytes();
        self.digital(r::LANE_CFG3, low);
        self.digital(r::LANE_CFG2, high);
    }

    fn trio(&self, count: u16) {
        self.digital(r::LANE_CFG23, 0x46);
        self.analog(r::ANA_CFG4, 0x08);
        self.analog(r::ANA_CFG5, 0x08);
        self.analog(r::ANA_CFG6, 0x1a);
        self.analog(r::ANA_CFG3, 0xaf);
        self.digital(r::LANE_CFG26, 0xa0);
        self.digital(r::LANE_CFG27, 0x25);
        self.digital(r::LANE_CFG1, 6);
        self.trio_settle(count);
        self.digital(r::LANE_CFG5, 0x20);
        self.digital(r::LANE_CFG20, 0);
        self.digital(r::LANE_CFG34, 0);
        self.digital(r::LANE_CFG35, 0x7f);
        self.digital(r::LANE_CFG36, 0x7f);
        self.digital(r::LANE_CFG6, 0x3e);
        self.digital(r::LANE_CFG7, 0x41);
        self.digital(r::LANE_CFG8, 0x41);
        self.digital(r::LANE_CFG9, 0x7f);
        self.digital(r::LANE_CFG10, 0);
        self.digital(r::LANE_CFG11, 0);
        self.digital(r::LANE_CFG17, 0x22);
        self.digital(r::LANE_CFG24, 2);
        self.digital(r::LANE_CFG51, 0x41);
        self.digital(r::LANE_CFG25, 0x33);
        self.digital(r::LANE_CFG55, 0x50);
        self.analog(r::ANA_CFG1, 0xa0);
        self.analog(r::ANA_CFG12, 1);
        self.analog(r::ANA_CFG13, 2);
        self.regs.write(r::CMN_CTRL0, 0x0e);
    }

    /// `data_rate_delta_table_1_2_5`, common timing and optional
    /// high-speed settings for each selected physical trio.
    fn tune(&self, band: Band, count: u16) {
        self.trio_settle(count);
        if band == Band::Low {
            self.digital(r::LANE_CFG17, 0x22);
        } else {
            self.digital(r::LANE_CFG17, 0xb2);
            self.analog(r::ANA_CFG2, 5);
            self.analog(r::ANA_CFG0, 0x60);
        }
        self.analog(r::ANA_CFG13, band.divider());
    }
}

/// Linux initializes every bank even for partial-width links.
pub(crate) fn pairs<M: Mmio>(regs: &M, plan: &Plan) {
    for n in [0, 7, 2, 4, 6] {
        Bank { regs, n }.pair(plan.split, plan.settle[n] as u8);
    }
}

pub(crate) async fn trios<M: Mmio, H: Sleep + ?Sized>(
    regs: &M,
    h: &H,
    plan: &Plan,
    tune: Duration,
) {
    for n in [1, 3, 5] {
        Bank { regs, n }.trio(plan.settle[n]);
    }
    for (i, setting) in plan.bands.iter().enumerate() {
        if let Some(band) = setting {
            let n = i * 2 + 1;
            Bank { regs, n }.tune(*band, plan.settle[n]);
            delay(h, tune).await;
        }
    }
}
