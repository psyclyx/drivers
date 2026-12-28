//! Lane programs of CSIPHY 2.4.0: `csiphy_2ph_v2_4_0_reg`,
//! `csiphy_2ph_v2_4_0_clk_ln_reg`, `csiphy_3ph_v2_4_0_reg` and the
//! `datarate_240_*` rows, in the order the tables list them.

use super::regs as r;
use super::wire::{Timeouts, Tuning};
use hw::{Mmio, Sleep, wait::delay};

/// `CLK_SEC_SEL | BIST_CLK_SEL`: a data lane follows the second clock.
const SECOND_CLOCK: u8 = 0x0a;
/// `CLK_EN_SEL`, on the lane that is the clock.
const IS_CLOCK: u8 = 0x04;

/// What the skew calibration words hold when the source asks for it.
/// `cam_csiphy_program_lane_settings` writes zeros otherwise.
const SKEW: [(usize, u8); 4] = [(0x94, 0xd7), (0x5c, 0x54), (0x60, 0xfd), (0x64, 0x7f)];

/// One lane bank.
pub(super) struct Bank<'a, M> {
    pub(super) regs: &'a M,
    pub(super) n: usize,
}

impl<M: Mmio> Bank<'_, M> {
    #[inline]
    fn put(&self, offset: usize, v: u8) {
        self.regs.write(r::lane(self.n, offset), u32::from(v));
    }
    fn all(&self, words: &[(usize, u8)]) {
        for &(offset, v) in words {
            self.put(offset, v);
        }
    }

    /// `csiphy_2ph_v2_4_0_reg` on a data or clock lane.
    async fn pair<H: Sleep + ?Sized>(
        &self,
        h: &H,
        t: &Timeouts,
        second: bool,
        settle: u8,
        skew: bool,
    ) {
        self.all(&[(0x94, 0), (0xa0, 0), (0x90, 0x0f), (0x98, 8), (0x94, 7)]);
        delay(h, t.pair).await;
        self.put(0x30, 0);
        if second {
            self.put(0x28, SECOND_CLOCK);
        }
        self.all(&[
            (0x00, 0x8c),
            (0x38, 0xfe),
            (0x2c, 0x01),
            (0x34, 0x0f),
            (0x1c, 0x0a),
            (0x14, 0x60),
            (0x3c, 0xb8),
            (0x04, 0x0c),
            (0x20, 0x00),
            (0x08, settle),
            (0x10, 0x52),
        ]);
        for (offset, v) in SKEW {
            self.put(offset, if skew { v } else { 0 });
        }
    }

    /// A differential data lane.
    pub(super) async fn data<H: Sleep + ?Sized>(
        &self,
        h: &H,
        t: &Timeouts,
        second: bool,
        settle: u8,
        skew: bool,
    ) {
        self.pair(h, t, second, settle, skew).await;
    }

    /// The clock lane: the data program first, then its own words
    /// (`cam_csiphy_program_dphy_clk_lane`).
    pub(super) async fn clock<H: Sleep + ?Sized>(
        &self,
        h: &H,
        t: &Timeouts,
        second: bool,
        settle: u8,
        skew: bool,
    ) {
        self.pair(h, t, second, settle, skew).await;
        let select = if second {
            SECOND_CLOCK | IS_CLOCK
        } else {
            IS_CLOCK
        };
        self.all(&[(0x28, select), (0x00, 0x80), (0x0c, 0xff), (0x38, 0x1f)]);
    }

    /// `csiphy_3ph_v2_4_0_reg` followed by the row for the source's rate
    /// (`cam_csiphy_cphy_data_rate_config`).
    pub(super) async fn trio<H: Sleep + ?Sized>(
        &self,
        h: &H,
        t: &Timeouts,
        settle: u16,
        tuning: Tuning,
    ) {
        self.all(&[(0x94, 0x0d), (0xf4, 0), (0xf8, 0), (0xfc, 0), (0xf0, 0xef)]);
        delay(h, t.trio).await;
        self.all(&[
            (0x04, 0x00),
            (0xe4, 0x00),
            (0xe8, 0x7f),
            (0xec, 0x7f),
            (0x18, 0x3e),
            (0x1c, 0x41),
            (0x20, 0x41),
            (0x24, 0x7f),
            (0x28, 0x00),
            (0x2c, 0x00),
            (0x64, 0x01),
            (0x44, 0xb2),
            (0x110, 0x35),
            (0xbc, 0xd0),
            (0x54, 0x00),
            (0x40, 0x00),
            (0x60, 0xa8),
            (0x84, 0x00),
            (0x90, 0x02),
        ]);
        let [low, high] = settle.to_le_bytes();
        self.all(&[
            (0x68, 0xf1),
            (0x6c, tuning.equalizer),
            (0x70, tuning.boost),
            (0x74, 0x00),
            (0x78, tuning.cdr),
            (0x88, 0x00),
            (0x8c, tuning.gain),
            (0x90, 0x02),
            (0x0c, low),
            (0x08, high),
            (0x10, 0x00),
            (0x14, tuning.pulse),
        ]);
    }
}
