//! ZDET ramps, QFuse compensation and mono/stereo discrimination.
//! linux: wcd937x_mbhc_get_result_params, wcd937x_mbhc_zdet_ramp,
//! wcd937x_wcd_mbhc_calc_impedance and wcd937x_wcd_mbhc_qfuse_cal.
use crate::{
    Controller, Error, Fault, Jack, Result, Timeouts, Wait,
    error::BUSY,
    io::Io,
    regs::{
        ANA_MBHC_BTN0, ANA_MBHC_ELECT, ANA_MBHC_MECH, ANA_MBHC_RESULT_1, ANA_MBHC_RESULT_2,
        ANA_MBHC_ZDET, DIGITAL_EFUSE_REG_0, HPH_PA_CTL2, HPH_R_ATEST, HPH_SURGE_HPHLR_SURGE_EN,
        MBHC_CTL_CLK, MBHC_NEW_CTL_2, MBHC_NEW_ZDET_ANA_CTL, MBHC_NEW_ZDET_RAMP_CTL,
    },
};
use hw::{
    Diag, Sleep,
    wait::{Paced, delay},
};
use soundwire::Bus;
/// Analog ramp range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Range {
    /// Below 32 Ω.
    Low,
    /// 32 to 400 Ω.
    Medium,
    /// Above 400 through 1200 Ω.
    High,
    /// Above 1200 Ω.
    VeryHigh,
}

/// Measured headphone topology.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Load {
    /// Both conductors open.
    Open,
    /// Single or tied channels.
    Mono,
    /// Independent left and right loads.
    Stereo,
}

/// Impedance in Ω, with open circuits represented by None.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Impedance {
    /// Left output.
    pub left: Option<u32>,
    /// Right output.
    pub right: Option<u32>,
    /// Estimated topology.
    pub load: Load,
}

impl Impedance {
    /// True if both headphone outputs are strictly above the threshold,
    /// treating an open conductor as the high end of the measurement range.
    /// Evaluate only for a physically present accessory.
    pub fn line_out(self, ohms: u32) -> bool {
        self.left.is_none_or(|z| z > ohms) && self.right.is_none_or(|z| z > ohms)
    }
}

const RAMP: Error = Error::Device(Fault::Ramp);
impl Range {
    /// Select a follow-up range given a reading in milliohms.
    pub const fn choose(milliohms: Option<u32>) -> Self {
        match milliohms {
            Some(..32_000) => Self::Low,
            Some(32_000..=400_000) => Self::Medium,
            Some(400_001..=1_200_000) => Self::High,
            _ => Self::VeryHigh,
        }
    }
    const fn settings(self) -> (u8, u8, u8, [u8; 3]) {
        match self {
            Self::Low => (4, 0, 4, [8, 0x14, 0x18]),
            Self::Medium => (2, 0, 3, [0x18, 0x7c, 0x90]),
            Self::High => (1, 4, 5, [0x18, 0x7c, 0x90]),
            Self::VeryHigh => (1, 6, 7, [0x18, 0x7c, 0x90]),
        }
    }
    /// Convert a complete ramp code to milliohms. Treat readings above
    /// 100 kΩ and sub-threshold codes as open circuits.
    pub const fn milliohms(self, raw: u16) -> Result<Option<u32>> {
        let c = (raw >> 14) as usize;
        let x = (raw & 0x3fff) as u32;
        if x == 0 || c == 0 {
            return Err(RAMP);
        }
        let d = if matches!(self, Self::Low) {
            [0, 30, 90, 30]
        } else {
            [0, 30, 30, 5]
        };
        let noff = self.settings().1;
        let base = 1u32 << (14 - noff);
        let scaled = x * d[c];
        if scaled <= base {
            if x < [3277, 1639, 820, 410, 205, 103, 52, 26][noff as usize] {
                return Ok(None);
            }
            return Err(RAMP);
        }
        let z = 86 * 16_384 * 1000 / (scaled - base);
        if z > 100_000_000 {
            return Ok(None);
        }
        Ok(Some(z))
    }
}
/// Apply the signed 0.25% per step QFuse correction. Input in
/// milliohms, output in whole ohms as reported by the codec API.
pub const fn compensate(milliohms: u32, fuse: u8) -> u32 {
    let delta = (fuse & 0x7f) as u64 * 25;
    let factor = if fuse & 0x80 != 0 {
        10_000 - delta
    } else {
        10_000 + delta
    };
    ((milliohms / 1000) as u64 * 10_000 / factor) as u32
}
// Compare relative errors to the independent and tied-channel models.
// The 9 Ω test shunt only affects the left load on a mono connection.
const fn stereo(left: u32, shunted: u32) -> bool {
    let l = left as u128;
    let s = shunted as u128;
    let mono = l * 9 / (l + 9);
    s.abs_diff(mono) * (l + s) > l.abs_diff(s) * (s + mono)
}
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn ramp(&mut self, range: Range, right: bool, t: &Timeouts) -> Result<Option<u32>> {
        let (ldo, offset, shift, btn) = range.settings();
        self.set(MBHC_NEW_ZDET_ANA_CTL, 0x70, ldo << 4).await?;
        for (i, v) in btn.into_iter().enumerate() {
            self.set(ANA_MBHC_BTN0.at(i + 5, 1), 0xfc, v).await?;
        }
        self.set(MBHC_NEW_ZDET_ANA_CTL, 0x0f, offset).await?;
        self.set(MBHC_NEW_ZDET_RAMP_CTL, 0x0f, shift).await?;
        let mask = if right { 0x40 } else { 0x80 };
        self.set(ANA_MBHC_ZDET, mask, mask).await?;
        self.set(ANA_MBHC_ZDET, 0x20, 0x20).await?;
        let mut wait = Paced::start(self.h, Wait::Ramp, t.ramp);
        let mut remaining = t.partial_reads;
        let high = loop {
            let high = self.read(ANA_MBHC_RESULT_2).await?;
            // The two upper bits are the ramp coefficient C1. The
            // usual terminating result is 2 or 3. A slow ramp may
            // yield coefficient 1 at the final observation.
            remaining = remaining.saturating_sub(1);
            if high & 0x80 != 0 || (t.partial_reads != 0 && remaining == 0 && high & 0x40 != 0) {
                break wait.ready(high);
            }
            wait.not_yet(high).await?;
        };
        let raw = u16::from_le_bytes([self.read(ANA_MBHC_RESULT_1).await?, high]);
        self.set(ANA_MBHC_ZDET, 0x20, 0).await?;
        if raw >> 14 == 1 && raw & 0x3fff != 0 {
            delay(self.h, t.partial_settle).await;
        }
        let mut wait = Paced::start(self.h, Wait::Drain, t.ramp);
        loop {
            let v = u16::from_le_bytes([
                self.read(ANA_MBHC_RESULT_1).await?,
                self.read(ANA_MBHC_RESULT_2).await?,
            ]);
            if v.trailing_zeros() >= 14 {
                wait.ready(());
                break;
            }
            wait.not_yet(v).await?;
        }
        self.set(ANA_MBHC_ZDET, mask, 0).await?;
        range.milliohms(raw)
    }
    async fn correct(&mut self, z: Option<u32>, right: bool) -> Result<Option<u32>> {
        let Some(value) = z else { return Ok(None) };
        let offset = 23 + 2 * usize::from(right) + usize::from(value >= 400_000);
        let fuse = self.read(DIGITAL_EFUSE_REG_0.at(offset, 1)).await?;
        Ok(Some(compensate(value, fuse)))
    }
    pub(crate) async fn measure(&mut self, left_open: bool, t: &Timeouts) -> Result<Impedance> {
        let saved = self
            .save([
                ANA_MBHC_ZDET,
                HPH_R_ATEST,
                HPH_PA_CTL2,
                HPH_SURGE_HPHLR_SURGE_EN,
                ANA_MBHC_BTN0.at(5, 1),
                ANA_MBHC_BTN0.at(6, 1),
                ANA_MBHC_BTN0.at(7, 1),
                MBHC_NEW_ZDET_ANA_CTL,
                MBHC_NEW_ZDET_RAMP_CTL,
                MBHC_CTL_CLK,
                MBHC_NEW_CTL_2,
                ANA_MBHC_MECH,
                ANA_MBHC_ELECT,
            ])
            .await?;
        let result = async {
            self.steps(&[
                (ANA_MBHC_ELECT, 0x80, 0),
                (MBHC_NEW_CTL_2, 0x70, 0),
                (ANA_MBHC_ELECT, 0x80, 0x80),
            ])
            .await?;
            self.scan(left_open, t).await
        }
        .await;
        self.restore(&saved, result).await
    }
    async fn scan(&mut self, left_open: bool, t: &Timeouts) -> Result<Impedance> {
        self.set(ANA_MBHC_ELECT, 0x80, 0).await?;
        if left_open {
            self.set(ANA_MBHC_MECH, 0x80, 0).await?;
        }
        self.set(ANA_MBHC_MECH, 1, 0).await?;
        self.set(HPH_SURGE_HPHLR_SURGE_EN, 0xc0, 0).await?;
        delay(self.h, t.surge).await;
        let mut left_raw = self.ramp(Range::Medium, false, t).await?;
        let mut range = Range::choose(left_raw);
        if range != Range::Medium {
            left_raw = self.ramp(range, false, t).await?;
        }
        let left = self.correct(left_raw, false).await?;
        if left.is_none() {
            range = Range::Medium;
        }
        let mut right_raw = self.ramp(range, true, t).await?;
        if left.is_none() && Range::choose(right_raw) != range {
            right_raw = self.ramp(Range::choose(right_raw), true, t).await?;
        }
        let right = self.correct(right_raw, true).await?;
        let load = match (left, right) {
            (None, None) => Load::Open,
            (Some(l), Some(r)) if !((l < 2 && r > 2) || (l > 2 && r < 2)) => {
                self.set(HPH_R_ATEST, 2, 2).await?;
                self.set(HPH_PA_CTL2, 0x40, 0).await?;
                let range = if l < 32 { Range::Low } else { Range::Medium };
                let measured = self.ramp(range, false, t).await?;
                self.set(HPH_R_ATEST, 2, 0).await?;
                let shunted = self.correct(measured, false).await?.ok_or(RAMP)?;
                if stereo(l, shunted) {
                    Load::Stereo
                } else {
                    Load::Mono
                }
            }
            _ => Load::Mono,
        };
        Ok(Impedance { left, right, load })
    }
}
impl Controller {
    /// Measure muted headphone outputs. Keep any jack plugged and
    /// stable during the test. All touched settings, including surge
    /// protection and button calibration, are restored after the scan.
    /// If the bus disappears, reset before resuming audio.
    pub async fn impedance<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<Impedance> {
        if self.playing.is_some() || self.jack == Jack::Wet {
            return Err(BUSY);
        }
        let links = self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            let left_open = self.headset.is_some_and(|cfg| cfg.left_open);
            io.measure(left_open, &self.cfg.timeouts).await
        }
        .await;
        self.finish(h, result)
    }
}
