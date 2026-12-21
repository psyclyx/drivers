//! DSPP0 color processing through the direct register interface.
//!
//! A [Profile] is a complete replacement. Packed PCC coefficients, gamma
//! words and piecewise curves use the bit representations in
//! `include/uapi/display/drm/msm_drm_pp.h`. The caller owns calibration
//! and all table storage. Programming finishes before [crate::Controller::submit_color]
//! returns. Unchanged frames can use [crate::Controller::submit].
//!
//! linux: techpack/display/msm/sde/sde_hw_color_proc_v4.c,
//! sde_hw_color_processing_v1_7.c, sde_hw_ctl.c and sde_color_processing.c.

use crate::{
    Error, Fault, Invalid, Result, read,
    regs::{
        HIST_INTR_CLEAR, HIST_INTR_EN, HIST_INTR_STATUS, IGC_C0, IGC_DITHER, IGC_OPMODE,
        MEMCOL_PWL0, MEMCOL_PWL2, PA_CONT, PA_DITH, PA_DITH_MATRIX, PA_HIST_CTRL, PA_HIST_DATA,
        PA_HUE, PA_LUTV, PA_LUTV_CTRL, PA_LUTV_SWAP, PA_OPMODE, PA_PWL_HOLD, PA_SAT, PA_VAL,
        PCC_COEFF, PCC_OP_MODE, PGC_C0, PGC_C0_INDEX, PGC_LUT_SWAP, PGC_OP_MODE, SZ_ADJ_CURVE_P0,
        SZ_ADJ_CURVE_P1, SZ_THRESHOLDS,
    },
    timing::matrix,
};
use hw::Mmio;

/// IGC 3.1 input transfer curves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InverseGamma<'a> {
    /// Twelve-bit entries per hardware channel C0 through C2.
    pub channels: &'a [[u16; 256]; 3],
    /// Dither strength from zero to fifteen. Zero disables dithering.
    pub strength: u8,
}

/// PGC 1.8 output transfer curves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Gamma<'a> {
    /// Packed hardware LUT words per channel C0 through C2.
    pub channels: &'a [[u32; 512]; 3],
    /// Round to eight bits.
    pub round: bool,
}

/// PCC 4.0 coefficients. Each triple targets red, green and blue outputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Polynomial {
    /// Constant term.
    pub constant: [u32; 3],
    /// Red term.
    pub r: [u32; 3],
    /// Green term.
    pub g: [u32; 3],
    /// Blue term.
    pub b: [u32; 3],
    /// Red times green.
    pub rg: [u32; 3],
    /// Red times blue.
    pub rb: [u32; 3],
    /// Green times blue.
    pub gb: [u32; 3],
    /// Red times green times blue.
    pub rgb: [u32; 3],
    /// Red squared.
    pub rr: [u32; 3],
    /// Green squared.
    pub gg: [u32; 3],
    /// Blue squared.
    pub bb: [u32; 3],
}

impl Polynomial {
    fn program(&self, m: &impl Mmio) {
        let terms = [
            &self.constant,
            &self.r,
            &self.g,
            &self.b,
            &self.rg,
            &self.rb,
            &self.gb,
            &self.rgb,
            &self.rr,
            &self.gg,
            &self.bb,
        ];
        for (i, &word) in terms.into_iter().flatten().enumerate() {
            m.write(PCC_COEFF.at(i, 4), word);
        }
    }
}

/// HSIC 1.7. A zero code bypasses the corresponding adjustment.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Hsic {
    /// Twelve-bit hue code.
    pub hue: u16,
    /// Saturation code.
    pub saturation: u16,
    /// Value code.
    pub value: u8,
    /// Contrast code.
    pub contrast: u8,
}

/// Two-bit hold controls shared by six-zone and memory color.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Hold {
    /// Saturation hold.
    pub saturation: u8,
    /// Value hold.
    pub value: u8,
}

impl Hold {
    fn valid(self) -> bool {
        self.saturation < 4 && self.value < 4
    }
    pub(crate) fn bits(self) -> u32 {
        u32::from(self.saturation) | (u32::from(self.value) << 2)
    }
}

/// One DSPP memory color region in the native packed representation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemoryColor {
    /// Adjustment parameters P0, P1 and P2.
    pub adjust: [u32; 3],
    /// Blend gain.
    pub gain: u32,
    /// Hue qualifier.
    pub hue: u32,
    /// Saturation qualifier.
    pub saturation: u32,
    /// Value qualifier.
    pub value: u32,
    /// Region hold controls.
    pub hold: Hold,
}

impl MemoryColor {
    fn program(&self, m: &impl Mmio, index: usize) {
        let [p0, p1, p2] = self.adjust;
        for (offset, v) in [p0, p1, self.hue, self.saturation, self.value]
            .into_iter()
            .enumerate()
        {
            m.write(MEMCOL_PWL0.at(index * 5 + offset, 4), v);
        }
        m.write(MEMCOL_PWL2.at(index * 2, 4), p2);
        m.write(MEMCOL_PWL2.at(index * 2 + 1, 4), self.gain);
    }
}

hw::flags! {
    /// Memory color exclusions, in the UAPI bit order.
    pub struct Protect(u8) {
        /// Hue.
        HUE=0,"MEMCOL_PROT_HUE";
        /// Saturation.
        SAT=1,"MEMCOL_PROT_SAT";
        /// Value.
        VAL=2,"MEMCOL_PROT_VAL";
        /// Contrast.
        CONT=3,"MEMCOL_PROT_CONT";
        /// Six-zone.
        SIXZONE=4,"MEMCOL_PROT_SIXZONE";
        /// Blending.
        BLEND=5,"MEMCOL_PROT_BLEND";
    }
}

impl Protect {
    pub(crate) fn bits(self) -> u32 {
        let v = u32::from(self.0);
        ((v & 7) << 22) | ((v & 8) << 15) | ((v & 16) << 13) | ((v & 32) >> 2)
    }
}

hw::flags! {
    /// Six-zone channel enables.
    pub struct Axes(u8) {
        /// Hue.
        HUE=0,"SIXZONE_HUE_ENABLE";
        /// Saturation.
        SAT=1,"SIXZONE_SAT_ENABLE";
        /// Value.
        VAL=2,"SIXZONE_VAL_ENABLE";
    }
}

/// One six-zone curve entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Point {
    /// P0 hue adjustment. Bit 26 resets the index and must be clear in the LUT.
    pub hue: u32,
    /// P1 packed saturation and value adjustments.
    pub sat_value: u32,
}

/// Six-zone 1.7 HSV correction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SixZone<'a> {
    /// Channels participating in correction.
    pub axes: Axes,
    /// Threshold qualifier.
    pub threshold: u32,
    /// Adjustment curve parameters.
    pub adjust: Point,
    /// Global hold controls.
    pub hold: Hold,
    /// Six groups of 64 curve locations.
    pub curve: &'a [Point; 384],
}

impl SixZone<'_> {
    fn program(&self, m: &impl Mmio) {
        // P0 advances the index. Write P1 first at each location.
        m.write(SZ_ADJ_CURVE_P0, 1 << 26);
        for p in self.curve {
            m.write(SZ_ADJ_CURVE_P1, p.sat_value);
            m.write(SZ_ADJ_CURVE_P0, p.hue);
        }
        for (i, v) in [self.threshold, self.adjust.hue, self.adjust.sat_value]
            .into_iter()
            .enumerate()
        {
            m.write(SZ_THRESHOLDS.at(i, 4), v);
        }
    }
}

/// PA dither 1.7. Independent of the output dither in PP0.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PictureDither {
    /// Four rows of four thresholds in the range 0 through 15.
    pub matrix: [u8; 16],
    /// Enable the offset.
    pub offset: bool,
    /// Four-bit dither strength.
    pub strength: u8,
}

/// Complete DSPP0 profile. The default bypasses all these processing blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Profile<'a> {
    /// Input transfer function.
    pub inverse_gamma: Option<InverseGamma<'a>>,
    /// Polynomial color correction.
    pub pcc: Option<&'a Polynomial>,
    /// Picture adjustments.
    pub hsic: Hsic,
    /// Skin color region.
    pub skin: Option<&'a MemoryColor>,
    /// Sky color region.
    pub sky: Option<&'a MemoryColor>,
    /// Foliage color region.
    pub foliage: Option<&'a MemoryColor>,
    /// Exclude memory colors from selected adjustments.
    pub protect: Protect,
    /// Six-zone correction.
    pub six_zone: Option<SixZone<'a>>,
    /// Picture dither.
    pub dither: Option<&'a PictureDither>,
    /// VLUT 1.8 transfer function, ten bits per sample.
    pub value_lut: Option<&'a [u16; 256]>,
    /// Output transfer function.
    pub gamma: Option<Gamma<'a>>,
    /// Measure the 256-bin V histogram.
    pub histogram: bool,
}

pub(crate) fn igc_word(sample: u16, first: bool) -> u32 {
    // The top-level write ports take a negative mask. Only DSPP0 participates.
    0xe000_0000 | (u32::from(first) << 25) | u32::from(sample)
}

impl Profile<'_> {
    fn regions(&self) -> [Option<&MemoryColor>; 3] {
        [self.skin, self.sky, self.foliage]
    }

    /// Validate every constrained code before any register access.
    pub fn validate(&self) -> Result<()> {
        if self.hsic.hue > 0xfff
            || self.protect.0 > 63
            || self
                .regions()
                .into_iter()
                .flatten()
                .any(|m| !m.hold.valid())
            || self.six_zone.is_some_and(|s| {
                !s.hold.valid()
                    || s.axes.is_empty()
                    || s.axes.0 > 7
                    || s.curve.iter().any(|p| p.hue & (1 << 26) != 0)
            })
            || self.value_lut.is_some_and(|t| t.iter().any(|&v| v > 1023))
            || self.inverse_gamma.is_some_and(|t| {
                t.strength > 15 || t.channels.as_flattened().iter().any(|&v| v > 4095)
            })
            || self
                .dither
                .is_some_and(|d| d.strength > 15 || d.matrix.iter().any(|&v| v > 15))
        {
            return Err(Error::Invalid(Invalid::Color));
        }
        Ok(())
    }

    fn transfer(&self, m: &impl Mmio) {
        if let Some(t) = self.inverse_gamma {
            for (i, channel) in t.channels.iter().enumerate() {
                for (j, &v) in channel.iter().enumerate() {
                    m.write(IGC_C0.at(i, 4), igc_word(v, j == 0));
                }
            }
            m.write(IGC_DITHER, u32::from(t.strength));
        }
        m.write(IGC_OPMODE, u32::from(self.inverse_gamma.is_some()));
        if let Some(pcc) = self.pcc {
            pcc.program(m);
        }
        m.write(PCC_OP_MODE, u32::from(self.pcc.is_some()));
        if let Some(t) = self.gamma {
            for i in 0..3 {
                m.write(PGC_C0_INDEX.at(i, 8), 0);
            }
            for j in 0..512 {
                for (i, c) in t.channels.iter().enumerate() {
                    m.write(PGC_C0.at(i, 8), c[j]);
                }
            }
            m.write(PGC_LUT_SWAP, 1);
            m.write(PGC_OP_MODE, 1 | (u32::from(t.round) << 1));
        } else {
            m.write(PGC_OP_MODE, 0);
        }
    }

    fn picture(&self, m: &impl Mmio) {
        let mut op = self.protect.bits() | (u32::from(self.histogram) << 16);
        let a = self.hsic;
        for (i, (reg, code)) in [
            (PA_HUE, u32::from(a.hue)),
            (PA_SAT, u32::from(a.saturation)),
            (PA_VAL, u32::from(a.value)),
            (PA_CONT, u32::from(a.contrast)),
        ]
        .into_iter()
        .enumerate()
        {
            m.write(reg, code);
            op |= u32::from(code != 0) << (25 + i);
        }
        let mut hold = 0;
        for (i, region) in self.regions().into_iter().enumerate() {
            if let Some(r) = region {
                r.program(m, i);
                hold |= r.hold.bits() << (i * 4);
                // Region registers are ordered skin, sky, foliage. Enables differ.
                op |= 1 << [5, 7, 6][i];
            }
        }
        if let Some(s) = self.six_zone {
            s.program(m);
            hold |= s.hold.bits() << 12;
            op |= u32::from(s.axes.0) << 29;
        }
        m.write(PA_PWL_HOLD, hold);
        m.write(PA_OPMODE, if op == 0 { 0 } else { op | (1 << 20) });
        if let Some(d) = self.dither {
            for (i, value) in matrix(&d.matrix) {
                m.write(PA_DITH_MATRIX.at(i, 4), value);
            }
            m.write(
                PA_DITH,
                1 | (u32::from(d.offset) << 1) | (u32::from(d.strength) << 4),
            );
        } else {
            m.write(PA_DITH, 0);
        }
        if let Some(t) = self.value_lut {
            for (i, &[a, b]) in t.as_chunks::<2>().0.iter().enumerate() {
                m.write(PA_LUTV.at(i, 4), u32::from(a) | (u32::from(b) << 16));
            }
            m.write(PA_LUTV_CTRL, 1);
            m.write(PA_LUTV_SWAP, 1);
        } else {
            m.write(PA_LUTV_CTRL, 0);
        }
    }

    pub(crate) fn program(&self, m: &impl Mmio) {
        self.transfer(m);
        self.picture(m);
    }
}

// SDE 6.6 uses dspp_tbl and dspp_pav_tbl in sde_hw_ctl.c. The separate
// per-unit DSPP sub-block flush register starts with major version seven.
pub(crate) const FLUSH: u32 = (1 << 13) | (1 << 3);
const DONE: u32 = 1 << 12;

/// One locked histogram remains readable across later frame submissions.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Histogram {
    Disabled,
    Armed,
    Locked,
}

impl Histogram {
    pub(crate) fn idle(m: &impl Mmio) -> Result<bool> {
        Ok((read(m, HIST_INTR_EN)? | read(m, HIST_INTR_STATUS)?) & DONE == 0)
    }
    fn mask(m: &impl Mmio, value: u32) -> Result<()> {
        m.write(HIST_INTR_EN, value);
        if (read(m, HIST_INTR_EN)? ^ value) & DONE != 0 {
            return Err(Error::Device(Fault::InterruptMask));
        }
        Ok(())
    }
    pub(crate) fn reset(&mut self, m: &impl Mmio, enable: bool) -> Result<()> {
        let mask = read(m, HIST_INTR_EN)? & !DONE;
        Self::mask(m, mask)?;
        m.write(HIST_INTR_CLEAR, DONE);
        m.write(PA_HIST_CTRL, 0);
        *self = if enable {
            Self::mask(m, mask | DONE)?;
            Self::Armed
        } else {
            Self::Disabled
        };
        Ok(())
    }

    pub(crate) fn capture(m: &impl Mmio) -> Result<bool> {
        if read(m, HIST_INTR_STATUS)? & DONE == 0 {
            return Ok(false);
        }
        let enabled = read(m, HIST_INTR_EN)?;
        if enabled & DONE == 0 {
            return Ok(false);
        }
        m.write(PA_HIST_CTRL, 1);
        Self::mask(m, enabled & !DONE)?;
        m.write(HIST_INTR_CLEAR, DONE);
        Ok(true)
    }

    pub(crate) fn event(&mut self) {
        if *self == Self::Armed {
            *self = Self::Locked;
        }
    }

    pub(crate) fn read(&mut self, m: &impl Mmio, bins: &mut [u32; 256]) -> Result<bool> {
        match self {
            Self::Disabled => Err(Error::Invalid(Invalid::State)),
            Self::Armed => Ok(false),
            Self::Locked => {
                for (i, bin) in bins.iter_mut().enumerate() {
                    *bin = read(m, PA_HIST_DATA.at(i, 4))? & 0xff_ffff;
                }
                self.reset(m, true)?;
                Ok(true)
            }
        }
    }
}
