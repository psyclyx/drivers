//! Shared class H, per-channel gain processing and auxiliary limiting.
//! linux: rx_macro_config_classh, rx_macro_config_compander,
//! rx_macro_wcd_clsh_imped_config, rx_macro_hd2_control and rx_macro_enable_vbat.
use super::{Output, Playback, Regs};
use crate::{
    Controller, Family, Result, Windows, rate_code,
    regs::{
        RX_BCL_VBAT_BCL_GAIN_UPD1, RX_BCL_VBAT_CFG, RX_BCL_VBAT_PATH_CTL,
        RX_CB_DECODE_CB_DECODE_CTL1, RX_CLSH_CRC, RX_CLSH_DECAY_CTRL, RX_CLSH_HPH_V_PA,
        RX_CLSH_K1_LSB, RX_CLSH_K1_MSB, RX_IDLE_DETECT_CFG3, RX_IDLE_DETECT_PATH_CTL,
        RX_SOFTCLIP_CRC, RX_SOFTCLIP_SOFTCLIP_CTRL, RX_TOP_HPHL_COMP_LUT, RX_TOP_HPHL_COMP_WR_LSB,
        RX_TOP_HPHL_COMP_WR_MSB, RX_TOP_SWR_CTRL,
    },
};
use hw::Mmio;
const LIMIT: [u8; 3] = [0xff, 3, 0];
/// Headphone path options.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headphone {
    /// Earpiece voltage mode shared by both interpolators.
    pub ear: bool,
    /// Low HiFi coefficient curve and delay, otherwise ultra-low power.
    pub high_fidelity: bool,
    /// Enable dynamic range compression.
    pub compander: bool,
    /// Second harmonic correction.
    pub hd2: bool,
    /// Enable silence detection.
    pub idle: bool,
}

/// Auxiliary output processing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aux {
    /// Enable the soft clip stage.
    pub soft_clip: bool,
    /// Keep the auxiliary high-pass filter enabled.
    pub high_pass: bool,
    /// Enable battery voltage and current limiting using the supplied PMIC decoder.
    pub limiter: bool,
}

/// Linux low-impedance gain ceiling and half-step trim. A zero ceiling
/// means no correction. Values below 4 ohms use the first row.
pub const fn impedance_gain(ohms: u16) -> (i8, bool) {
    let value = match ohms {
        0..=4 => -14,
        5 => -12,
        6 => -9,
        7 => -7,
        8 => -6,
        9 => -5,
        10 => -4,
        11 | 12 => -3,
        _ => 0,
    };
    (value, matches!(ohms, 6 | 12))
}
// Hardware compander curves in increasing step order, packed as
// twelve-bit coefficients. linux: rx-macro.c comp_coeff_table.
const CURVES: [[u16; 25]; 2] = [
    [
        64, 76, 90, 107, 127, 151, 179, 213, 253, 301, 358, 423, 504, 599, 711, 843, 1001, 1187,
        1405, 1680, 2001, 2377, 2816, 3329, 3929,
    ],
    [
        64, 76, 90, 107, 128, 152, 180, 213, 254, 302, 358, 425, 504, 598, 708, 847, 1008, 1198,
        1419, 1678, 1980, 2390, 2831, 3347, 3951,
    ],
];
impl Headphone {
    /// Six zone levels, the greatest attenuation, the path gain and the
    /// step of the analog gain. linux: lpass-cdc-comp.c
    /// lpass_cdc_update_compander_setting and comp_setting_table.
    const fn zones(self) -> [u8; 9] {
        if self.ear {
            [6, 18, 30, 42, 48, 48, 220, 12, 12]
        } else if self.high_fidelity {
            [6, 18, 30, 42, 54, 60, 196, 0, 12]
        } else {
            [6, 18, 33, 48, 63, 72, 196, 12, 12]
        }
    }
    fn threshold(self, s: Playback) -> Option<u8> {
        self.idle
            .then_some(if s.width == 16 && s.mix.is_none_or(|m| m.width == 16) {
                0xff
            } else {
                3
            })
    }
}
impl<M: Mmio> Windows<M> {
    fn compander(&self, r: &Regs, h: Headphone, rate: u8, on: bool) -> Result<()> {
        let delay = match rate {
            0..=5 => 3,
            6..=7 => 1,
            8..=10 => 2,
            _ => 0,
        };
        self.set(r.cfg3, 3, if on { delay } else { 3 })?;
        if !h.compander {
            return Ok(());
        }
        let reg = r.compander;
        if on {
            if let Some(zones) = r.zones {
                for (n, v) in h.zones().into_iter().enumerate() {
                    self.write(zones.at(n, 4), v);
                }
            }
            self.steps(&[(reg, 1, 1), (reg, 2, 2), (reg, 2, 0), (r.cfg, 2, 2)])
        } else {
            self.steps(&[(reg, 4, 4), (r.cfg, 2, 0), (reg, 1, 0), (reg, 4, 0)])
        }
    }
    /// Headphones with PCM data only have the shared class H stage.
    fn plain_headphone(&self, r: &Regs, ear: bool, on: bool) -> Result<()> {
        if on {
            self.bits(r.cfg, 8, true)?;
            self.bits(r.cfg1, 1, true)?;
            self.class_h(r, ear)
        } else {
            self.bits(r.cfg1, 1, false)?;
            self.bits(r.cfg, 0x48, false)?;
            self.bits(r.half, 1, false)
        }
    }
    fn class_h(&self, r: &Regs, ear: bool) -> Result<()> {
        self.steps(&[
            (RX_CLSH_K1_LSB, 0xff, 0xc0),
            (RX_CLSH_K1_MSB, 15, 0),
            (RX_CLSH_HPH_V_PA, 0x3f, if ear { 0x39 } else { 0x1c }),
            (RX_CLSH_DECAY_CTRL, 7, 0),
            (r.cfg, 0x40, 0x40),
        ])
    }
    fn headphone(&self, i: usize, r: &Regs, h: Headphone, rate: u8, on: bool) -> Result<()> {
        let lut = RX_TOP_HPHL_COMP_LUT.at(i, 0x14);
        let (delay, harmonic) = (r.delay, r.harmonic);
        if on {
            // Class H DSM selection also turns on its look-ahead delay.
            self.bits(r.cfg, 8, true)?;
            self.bits(r.cfg1, 1, true)?;
            if h.compander {
                for coeff in CURVES[usize::from(h.high_fidelity)] {
                    let [low, high] = coeff.to_le_bytes();
                    self.write(RX_TOP_HPHL_COMP_WR_LSB.at(i, 0x14), low);
                    self.write(RX_TOP_HPHL_COMP_WR_MSB.at(i, 0x14), high);
                }
            }
            if h.idle {
                self.bits(RX_IDLE_DETECT_PATH_CTL, 1 << i, true)?;
            }
            if h.hd2 {
                self.set(harmonic, 0x3c, 0x14)?;
                self.bits(r.cfg, 4, true)?;
            }
            if i == 0 && h.ear {
                self.bits(r.cfg1, 2, true)?;
            } else {
                self.bits(lut, 0x80, true)?;
            }
            self.bits(delay, 0x20, !h.high_fidelity)?;
            self.compander(r, h, rate, true)?;
            self.class_h(r, h.ear)?;
        } else {
            self.compander(r, h, rate, false)?;
            if i == 0 && h.ear {
                self.bits(r.cfg1, 2, false)?;
            }
            self.bits(lut, 0x80, false)?;
            self.bits(delay, 0x20, true)?;
            if h.hd2 {
                self.bits(r.cfg, 4, false)?;
                self.set(harmonic, 0x3c, 0)?;
            }
            if h.idle {
                self.bits(RX_IDLE_DETECT_PATH_CTL, 1 << i, false)?;
            }
            self.bits(r.cfg1, 1, false)?;
            self.bits(r.cfg, 0x48, false)?;
            self.bits(r.half, 1, false)?;
        }
        Ok(())
    }
    fn limiter(&self, r: &Regs, on: bool) -> Result<()> {
        if !on && r.zones.is_some() {
            for n in (0..3).rev() {
                self.bits(RX_CB_DECODE_CB_DECODE_CTL1.at(n, 4), 1, false)?;
            }
        }
        if on {
            self.bits(RX_BCL_VBAT_PATH_CTL, 0x10, true)?;
            self.bits(RX_BCL_VBAT_CFG, 1, true)?;
        }
        self.bits(r.cfg1, 0x80, on)?;
        self.bits(r.sec7, 2, on)?;
        self.bits(RX_BCL_VBAT_CFG, 2, !on)?;
        self.bits(r.cfg1, 2, on)?;
        for n in 0..9 {
            self.write(
                RX_BCL_VBAT_BCL_GAIN_UPD1.at(n, 4),
                if on { LIMIT[n % 3] } else { 0 },
            );
        }
        if on && r.zones.is_some() {
            for n in 0..3 {
                self.bits(RX_CB_DECODE_CB_DECODE_CTL1.at(n, 4), 1, true)?;
            }
        }
        if !on {
            self.bits(RX_BCL_VBAT_CFG, 1, false)?;
            self.bits(RX_BCL_VBAT_PATH_CTL, 0x10, false)?;
        }
        Ok(())
    }
    fn aux(&self, r: &Regs, aux: Aux, on: bool) -> Result<()> {
        let clock = aux.soft_clip || aux.limiter;
        if on && clock {
            self.bits(RX_SOFTCLIP_CRC, 1, true)?;
        }
        if aux.soft_clip {
            self.bits(RX_SOFTCLIP_SOFTCLIP_CTRL, 1, on)?;
        }
        self.bits(r.cfg1, 4, aux.high_pass || !on)?;
        self.bits(r.cfg, 8, on)?;
        self.bits(r.cfg, 0x10, on)?;
        if aux.limiter {
            self.limiter(r, on)?;
        }
        if !on && clock {
            self.bits(RX_SOFTCLIP_CRC, 1, false)?;
        }
        Ok(())
    }
}
impl<M: Mmio> Controller<M> {
    // linux: rx_macro_vbat_bcl_gsm_mode_func_get and _put.
    /// Read the GSM burst mode bit from the battery current limiter.
    pub fn gsm_mode(&self) -> Result<bool> {
        self.running()?;
        self.check_decoder()?;
        Ok(self.io.read(RX_BCL_VBAT_CFG)? & 4 != 0)
    }
    /// Select GSM burst handling independently of the limiter enable
    /// and auxiliary soft clipping. The PMIC decoder must be configured.
    pub fn set_gsm_mode(&mut self, enabled: bool) -> Result<()> {
        self.running()?;
        self.check_decoder()?;
        self.io
            .latch(RX_BCL_VBAT_CFG, 4, if enabled { 4 } else { 0 })
    }
    pub(super) fn verify_power(&self, s: Playback, r: &Regs) -> Result<()> {
        let Output::Aux(aux) = s.output else {
            return Ok(());
        };
        if aux.limiter || aux.soft_clip {
            self.io.expect(RX_SOFTCLIP_CRC, 1, 1)?;
        }
        if aux.soft_clip {
            self.io.expect(RX_SOFTCLIP_SOFTCLIP_CTRL, 1, 1)?;
        }
        if aux.limiter {
            self.check_decoder()?;
            self.io.expect(RX_BCL_VBAT_PATH_CTL, 0x10, 0x10)?;
            self.io.expect(RX_BCL_VBAT_CFG, 3, 1)?;
            self.io.expect(r.cfg1, 0x82, 0x82)?;
            self.io.expect(r.sec7, 2, 2)?;
            for n in 0..9 {
                self.io
                    .expect(RX_BCL_VBAT_BCL_GAIN_UPD1.at(n, 4), 0xff, LIMIT[n % 3])?;
            }
        }
        Ok(())
    }
    pub(super) fn processing(&self, s: Playback, r: &Regs, on: bool) -> Result<()> {
        // The transitioning route is absent from self.playback on
        // both entry and teardown. All other consumers retain their votes.
        let sole = self.playback.iter().all(Option::is_none);
        if sole && on {
            self.io.bits(RX_CLSH_CRC, 1, true)?;
        }
        match s.output {
            Output::Aux(a) => self.io.aux(r, a, on)?,
            Output::Left(h) | Output::Right(h) if self.pcm => {
                self.io.plain_headphone(r, h.ear, on)?;
                let shared = self
                    .playback
                    .iter()
                    .flatten()
                    .any(|a| a.settings.output.headphone().is_some());
                // Native rates run the link at another clock.
                if !shared && rate_code(s.rate)?.1 == Family::Integer {
                    self.io.bits(RX_TOP_SWR_CTRL, 2, on)?;
                }
            }
            Output::Left(h) | Output::Right(h) => {
                let threshold = self
                    .playback
                    .iter()
                    .flatten()
                    .filter_map(|a| a.settings.output.headphone()?.threshold(a.settings))
                    .chain(h.threshold(s).filter(|_| on))
                    .min()
                    .unwrap_or(0);
                if h.idle && on {
                    self.io.write(RX_IDLE_DETECT_CFG3, threshold);
                }
                self.io
                    .headphone(s.output.channel().index(), r, h, rate_code(s.rate)?.0, on)?;
                if h.idle && !on {
                    self.io.write(RX_IDLE_DETECT_CFG3, threshold);
                }
            }
        }
        if sole && !on {
            self.io.bits(RX_CLSH_CRC, 1, false)?;
        }
        Ok(())
    }
}
