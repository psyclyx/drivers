//! Embedded GS M-PHY, with banked PCS registers through UniPro and
//! direct, per-lane PMA registers. The two embedded EVT tables use the
//! same trims and sequencing. This code uses the normal operating mode.
//!
//! linux: `zuma/ufs-cal-if.c`, `zuma/ufs-cal.h` and `ufs_call_cal()`
//! in `drivers/ufs/ufs-exynos.c`.

use super::{Exynos, regs as r};
use crate::platform::{read, update};
use crate::{Fault, Invalid, Result, Wait};
use hw::{Fence, Field, Hal, Mmio, Reg, wait};

/// Clock-dependent hardware fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timings {
    /// Core cycles per microsecond for interrupt aggregation.
    pub cycles_us: u32,
    /// Sixteenths of a nanosecond, truncated, for UniPro 1.8.
    pub unipro_period: u32,
    /// MCLK period in nanoseconds. Halfway cases round down.
    pub pcs_period: u8,
    /// TX line reset duration in MCLK cycles, high byte first.
    pub tx_reset: [u8; 3],
    /// RX detection time in MCLK cycles, high byte first.
    pub rx_reset: [u8; 3],
}

impl Timings {
    /// linux: `__get_mclk_period_unipro_18()`, `__get_round_off()`,
    /// `__get_line_reset_ticks()`, `exynos_ufs_fit_aggr_timeout()`.
    pub fn for_mclk(hz: u32) -> Result<Self> {
        // The PCS field is 8 bits. Halfway cases round down, so a
        // period of exactly 255.5 ns is the slowest we can express.
        const MIN_HZ: u32 = 2_000_000_000u32.div_ceil(2 * u8::MAX as u32 + 1);
        if !(MIN_HZ..1_024_000_000).contains(&hz) {
            return Err(Invalid::Clock(hz).into());
        }
        let cycles_us = hz / 1_000_000;
        // Bias by strictly less than half a period so a tie rounds down.
        let period = (1_000_000_000 + (hz - 1) / 2) / hz;
        let pcs_period = period as u8;
        // The 10-bit cycles_us bound also bounds each product below
        // 2^24 cycles, so the top byte is empty.
        let ticks = |cycles: u32| {
            let [_, a, b, c] = cycles.to_be_bytes();
            [a, b, c]
        };
        Ok(Self {
            cycles_us,
            unipro_period: (16_000_000_000u64 / u64::from(hz)) as u32,
            pcs_period,
            // 3200/1_000_000 and 1000/1_000_000 in lowest terms.
            tx_reset: ticks(2 * hz / 625),
            rx_reset: ticks(hz / 1000),
        })
    }
}

/// Correct peer HS adaptation lengths. In coarse units the minimum is
/// two. In fine units the length plus one must be divisible by four.
/// linux: `__config_uic(UNIPRO_ADAPT_LENGTH)`.
#[must_use]
pub const fn adapt_length(n: u8) -> u8 {
    match n {
        0x00..=0x7f => n | 3,
        0x80 | 0x81 => 0x82,
        _ => n,
    }
}

// Analogue values for the embedded M-PHY. The programming order is
// significant. Finish each write on both lanes before the next trim.
const COMMON: &[(Reg<u32>, u8)] = &[
    (r::PMA_COMN_014, 0x19),
    (r::PMA_COMN_02C, 0x44),
    (r::PMA_COMN_030, 0xc4),
    (r::PMA_COMN_034, 0xc3),
    (r::PMA_COMN_03C, 0x88),
    (r::PMA_COMN_058, 0x1a),
    (r::PMA_COMN_064, 0x04),
    (r::PMA_COMN_150, 0x88),
    (r::PMA_COMN_19C, 0x4c),
    (r::PMA_COMN_1A0, 0x4c),
];
const LANE: &[(Reg<u32>, u8)] = &[
    (r::PMA_TRSV_804, 0x44),
    (r::PMA_TRSV_808, 0x44),
    (r::PMA_TRSV_80C, 0x00),
    (r::PMA_TRSV_810, 0x18),
    (r::PMA_TRSV_814, 0xc0),
    (r::PMA_TRSV_81C, 0x1c),
    (r::PMA_TRSV_BB0, 0x8c),
    (r::PMA_TRSV_9F0, 0xd0),
    (r::PMA_TRSV_A20, 0xfa),
    (r::PMA_TRSV_A24, 0x60),
    (r::PMA_TRSV_8D0, 0x30),
    (r::PMA_TRSV_8E4, 0x05),
    (r::PMA_TRSV_8F4, 0x05),
    (r::PMA_TRSV_934, 0x1a),
    (r::PMA_TRSV_938, 0x12),
    (r::PMA_TRSV_93C, 0x5e),
    (r::PMA_TRSV_964, 0x2a),
    (r::PMA_TRSV_980, 0x54),
    (r::PMA_TRSV_998, 0x54),
    (r::PMA_TRSV_9CC, 0x00),
    (r::PMA_TRSV_9D0, 0x00),
    (r::PMA_TRSV_AAC, 0x00),
    (r::PMA_TRSV_AB0, 0x02),
];

#[derive(Debug, Clone, Copy)]
pub(super) enum Phase {
    Train,
    Linked,
    Change { hs: bool },
    Changed { lanes: u8 },
    Sleep,
    Wake,
}

impl<V: Mmio, R> Exynos<V, R> {
    // linux: __set_pcs(). Select a receiver (4, 5) or transmitter (0, 1)
    // for a single MIB write. Always leave selector 0 for UniPro.
    fn pcs(&self, rx: bool, reg: Reg<u32>, value: u8) {
        const WSTRB: u32 = 0x0f00_0000;
        let u = &self.windows.unipro;
        let base = if rx { 4 } else { 0 };
        for lane in 0..self.available {
            let select = WSTRB | (base + u32::from(lane));
            u.write(r::UNIP_COMP_AXI_AUX_FIELD, select);
            u.write(reg, u32::from(value));
            u.write(r::UNIP_COMP_AXI_AUX_FIELD, WSTRB);
        }
    }

    fn reset_ticks(&self, rx: bool, base: Reg<u32>, values: [u8; 3]) {
        // Unlike the independent MIBs, all three bytes of a line-reset
        // count are written to one lane before moving to the next.
        let u = &self.windows.unipro;
        for lane in 0..self.available {
            let index = (if rx { 4 } else { 0 }) + u32::from(lane);
            for (i, value) in values.iter().enumerate() {
                u.write(r::UNIP_COMP_AXI_AUX_FIELD, 0x0f00_0000 | index);
                u.write(base.at(i, 4), u32::from(*value));
                u.write(r::UNIP_COMP_AXI_AUX_FIELD, 0x0f00_0000);
            }
        }
    }

    fn pcs_init(&self) {
        let u = &self.windows.unipro;
        let t = self.timings;
        u.write(r::UNIP_COMP_CLK_PERIOD, t.unipro_period);
        u.write(r::PCS_COMMON_200, 0x40);
        u.write(r::PCS_REF_CLOCK, self.reference.pcs());
        self.pcs(true, r::PCS_RX_PERIOD, t.pcs_period);
        self.pcs(false, r::PCS_TX_PERIOD, t.pcs_period);
        self.pcs(false, r::PCS_TX_A9, 2);
        self.reset_ticks(false, r::PCS_TX_LINE_RESET, t.tx_reset);
        self.pcs(true, r::PCS_RX_11, 0);
        self.reset_ticks(true, r::PCS_RX_LINE_RESET, t.rx_reset);
        self.pcs(true, r::PCS_RX_2F, 0x79);
        self.pcs(true, r::PCS_RX_84, 1);
        self.pcs(false, r::PCS_TX_04, 1);
        self.pcs(true, r::PCS_RX_25, 0xf6);
        self.pcs(false, r::PCS_TX_7F, 0);
        u.write(r::PCS_COMMON_200, 0);
        u.write(r::UNIP_PA_LOCAL_TX_LCC_ENABLE, 0);
        u.write(r::UNIP_N_DEVICEID, 0);
        u.write(r::UNIP_N_DEVICEID_VALID, 1);
        u.write(r::UNIP_T_PEERDEVICEID, 1);
        u.write(r::UNIP_T_CONNECTIONSTATE, 1);
    }

    fn lanes(&self, reg: Reg<u32>, value: u8, range: core::ops::Range<u8>) {
        for lane in range {
            self.windows.pma.write(
                reg.at(usize::from(lane), r::PHY_PMA_LANE_OFFSET),
                u32::from(value),
            );
        }
    }

    async fn train<H: Hal + ?Sized>(&self, h: &H) -> Result<()> {
        self.pcs_init();
        h.fence(Fence::Full);
        let pma = &self.windows.pma;
        pma.write(r::PMA_CAL_CTRL, 8);
        for &(reg, value) in COMMON {
            pma.write(reg, u32::from(value));
        }
        for &(reg, value) in LANE {
            self.lanes(reg, value, 0..self.available);
        }
        pma.write(r::PMA_CAL_CTRL, 12);
        pma.write(r::PMA_CAL_CTRL, 0);
        h.fence(Fence::Full);
        // linux: ufs30_cal_done_wait(). Propagate a missing CAL_DONE
        // before allowing the link to attempt a startup.
        for lane in 0..self.available {
            let ready = r::PMA_CAL_DONE.at(usize::from(lane), r::PHY_PMA_LANE_OFFSET);
            wait::delay(h, self.timeouts.settle).await;
            wait::bit(
                h,
                Wait::PhyCalibration { lane },
                pma,
                ready,
                Field::bit(0),
                true,
                self.timeouts.calibration,
            )
            .await?;
        }
        Ok(())
    }

    // linux: ufs_cal_post_link(), lane1_sq_off.
    fn linked(&self) -> Result<()> {
        let u = &self.windows.unipro;
        for reg in [
            r::UNIP_PA_PEERRXHSADAPTREFRESH,
            r::UNIP_PA_PEERRXHSADAPTINITIAL,
        ] {
            let raw = read(u, reg)?;
            let value = adapt_length(raw as u8);
            if raw as u8 != value {
                u.write(reg, (raw & !0xff) | u32::from(value));
            }
        }
        u.write(r::UNIP_PA_DBG_MODE, 1);
        u.write(r::UNIP_PA_SAVECONFIGTIME, 1000);
        u.write(r::UNIP_PA_DBG_MODE, 0);
        self.lanes(r::PMA_RX_SQUELCH, 8, self.connected..self.available);
        self.lanes(r::PMA_RX_POWER, 0x3a, self.connected..self.available);
        Ok(())
    }

    // linux: ufs_cal_pre_pmc(), calib_of_{pwm,hs_rate_a,hs_rate_b}.
    fn change(&self, hs: bool) -> Result<()> {
        const LOCAL: [u32; 3] = [8064, 28224, 20160];
        const PEER: [u32; 3] = [12000, 32000, 16000];
        let u = &self.windows.unipro;
        update(u, r::UNIP_DL_ERROR_IRQ_MASK, 1 << 15, 1 << 15)?;
        if hs {
            u.write(r::UNIP_PA_TXHSADAPTTYPE, 1);
        }
        for (base, times) in [
            (r::UNIP_DL_TIMEOUT, LOCAL),
            (r::UNIP_PA_PWRMODEUSERDATA, PEER),
            (r::UNIP_DME_PWR_REQ_LOCALL2TIMER, LOCAL),
            (r::UNIP_DME_PWR_REQ_REMOTEL2TIMER, PEER),
        ] {
            for (i, time) in times.into_iter().enumerate() {
                u.write(base.at(i, 4), time);
            }
        }
        Ok(())
    }

    fn verify_lanes(&self, want: u8) -> Result<()> {
        let actual = self.lane_count(r::UNIP_PA_ACTIVERXDATALENS, r::UNIP_PA_ACTIVETXDATALENS)?;
        if actual != want || actual > self.connected {
            return Err(Fault::LinkBroken.into());
        }
        Ok(())
    }

    fn sleep(&self) {
        self.lanes(r::PMA_RX_SQUELCH, 8, 0..self.connected);
        self.lanes(r::PMA_RX_POWER, 0x3a, 0..self.connected);
        self.windows.pma.write(r::PMA_POWER, 0x51);
        self.lanes(r::PMA_TRSV_POWER, 0x30, 0..self.available);
        self.lanes(r::PMA_TRSV_POWER, 0x33, 0..self.available);
    }

    async fn wake<H: Hal + ?Sized>(&self, h: &H) {
        self.windows.pma.write(r::PMA_POWER, 0x11);
        h.fence(Fence::Full);
        wait::delay(h, self.timeouts.wake).await;
        self.lanes(r::PMA_RX_SQUELCH, 0, 0..self.connected);
        self.lanes(r::PMA_RX_POWER, 0x30, 0..self.connected);
        self.lanes(r::PMA_TRSV_POWER, 0x32, 0..self.available);
        self.lanes(r::PMA_TRSV_POWER, 0x22, 0..self.available);
    }

    // linux: ufs_call_cal(). Hold MCLK running, and permit APB stops
    // again on every return path, including a PHY timeout.
    pub(super) async fn calibrate<H: Hal + ?Sized>(&self, h: &H, phase: Phase) -> Result<()> {
        let hci = &self.windows.hci;
        update(
            hci,
            r::HCI_FORCE_HCS,
            r::UNIPRO_MCLK_STOP_EN | r::MPHY_APBCLK_STOP_EN,
            0,
        )?;
        h.fence(Fence::Full);
        let result = match phase {
            Phase::Train => self.train(h).await,
            Phase::Linked => self.linked(),
            Phase::Change { hs } => self.change(hs),
            Phase::Changed { lanes } => self.verify_lanes(lanes),
            Phase::Sleep => {
                self.sleep();
                Ok(())
            }
            Phase::Wake => {
                self.wake(h).await;
                Ok(())
            }
        };
        h.fence(Fence::Full);
        update(
            hci,
            r::HCI_FORCE_HCS,
            r::MPHY_APBCLK_STOP_EN,
            r::MPHY_APBCLK_STOP_EN,
        )?;
        h.fence(Fence::Full);
        result
    }
}
