//! DQE v4 color stages, histograms and tone control.
//! linux: cal_9865/dqe_reg.c and cal_common/dqe_cal.h.
use crate::{
    Error, Invalid, Result, read,
    regs::{
        DQE_ATC_AMBIENT_LIGHT, DQE_ATC_BACK_LIGHT, DQE_ATC_CDF_DIV, DQE_ATC_CONTROL,
        DQE_ATC_CTMODE, DQE_ATC_DIMMING_CONTROL, DQE_ATC_DIMMING_DONE_INTR, DQE_ATC_DSTEP,
        DQE_ATC_GAIN, DQE_ATC_GAIN_LIMIT, DQE_ATC_GT_CONTROL, DQE_ATC_HE_CLIP_MAX,
        DQE_ATC_HE_CLIP_MIN, DQE_ATC_PARTIAL_IBSI_P1, DQE_ATC_PARTIAL_IBSI_P2, DQE_ATC_PPEN,
        DQE_ATC_SCALE_MODE, DQE_ATC_TDRMINMAX, DQE_ATC_THRESHOLD, DQE_ATC_WEIGHT, DQE_CGC_DITHER,
        DQE_DEGAMMA_CON, DQE_DEGAMMA_POSX, DQE_DISP_DITHER, DQE_GAMMA_MATRIX_COEFF0,
        DQE_GAMMA_MATRIX_CON, DQE_GAMMA_MATRIX_OFFSET0, DQE_LINEAR_MATRIX_COEFF0,
        DQE_LINEAR_MATRIX_CON, DQE_LINEAR_MATRIX_OFFSET0, DQE_RCD, DQE_REGAMMA0_CON,
        DQE_REGAMMA0_LUT, DQE_REGAMMA1_CON, DQE_REGAMMA1_LUT, DQE_REGAMMA2_CON, DQE_REGAMMA2_LUT,
        DQE_TOP_FRM_PXL_NUM, DQE_TOP_FRM_SIZE, DQE_TOP_IMG_SIZE, DQE_TOP_LPD_ATC_CON,
        DQE_TOP_LPD_MODE_CONTROL, DQE_TOP_PARTIAL_CON, DQE_TOP_PARTIAL_START, DQE_TOP_VER,
    },
    update,
};
use hw::{Mmio, Reg};
use scanout::Rect;
pub mod histogram;
pub use histogram::Secure;
const BAD: Error = Error::Invalid(Invalid::Color);
/// Frame-dependent ATC normalization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grid {
    /// Inverse primary grid spacing.
    pub primary: u32,
    /// Inverse secondary grid spacing.
    pub secondary: u32,
    /// Shift and divisor for cumulative histogram.
    pub cdf: u32,
}

impl Grid {
    /// Size arithmetic is widened before multiplying by 481.
    pub fn calculate(width: u16, height: u16) -> Result<Self> {
        if !(1..=8190).contains(&width) || !(1..=8190).contains(&height) {
            return Err(BAD);
        }
        let x = u32::from(width).div_ceil(8);
        let y = u32::from(height).div_ceil(16);
        let pixels = u32::from(width) * u32::from(height);
        let ratio = (481 * u64::from(pixels) / (255 << 14)) as u32;
        let shift = ratio.max(1).next_power_of_two().ilog2();
        let divisor = ((1 << 14) / (pixels >> shift) * 255).min(0x3fff);
        Ok(Self {
            primary: ((16384 / y) << 16) | (16384 / x),
            secondary: ((32768 / y) << 16) | (32768 / x),
            cdf: (shift << 16) | divisor,
        })
    }
}
/// Temporal and spatial dithering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dither {
    /// Dithering mode.
    pub temporal: bool,
    /// Enable frame offset.
    pub frame_control: bool,
    /// Two-bit frame offset.
    pub offset: u8,
    /// Three component selection bits.
    pub tables: u8,
}

impl Dither {
    /// Hardware DITHER register.
    pub const fn word(self) -> Result<u32> {
        if self.offset > 3 || self.tables > 7 {
            return Err(BAD);
        }
        Ok(1 | ((self.temporal as u32) << 1)
            | ((self.frame_control as u32) << 2)
            | ((self.offset as u32) << 3)
            | ((self.tables as u32) << 5))
    }
}
/// Color matrix in signed hardware coefficient units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Matrix {
    /// Row-major 3 by 3 transform.
    pub coefficients: [i16; 9],
    /// Component offsets.
    pub offsets: [i16; 3],
}

/// Input or output transfer curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Curve {
    /// Thirteen-bit thresholds.
    pub x: [u16; 33],
    /// Thirteen-bit values.
    pub y: [u16; 33],
}

impl Curve {
    fn valid(&self) -> bool {
        self.x.iter().chain(&self.y).all(|&n| n <= 8191)
    }
    fn program(&self, m: &impl Mmio, start: Reg<u32>) {
        for (index, arr) in [&self.x, &self.y].into_iter().enumerate() {
            for (i, values) in arr.chunks(2).enumerate() {
                let hi = values.get(1).copied().unwrap_or(0);
                m.write(
                    start.at(17 * index + i, 4),
                    u32::from(values[0]) | u32::from(hi) << 16,
                );
            }
        }
    }
}
/// Histogram selection and optional exclusion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Histogram {
    /// Region of interest.
    pub region: Option<Rect>,
    /// Exclude this rectangle.
    pub block: Option<Rect>,
    /// Eleven-bit RGB weights.
    pub weights: [u16; 3],
    /// Ten-bit threshold.
    pub threshold: u16,
    /// Select later pipeline tap.
    pub post: bool,
    /// Use luma source.
    pub luma: bool,
}

/// Global tone and histogram equalization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Equalize {
    /// Six-bit interpolation step.
    pub step: u8,
    /// Nine-bit interpolation weight.
    pub weight: u16,
    /// Minimum clip values.
    pub minimum: [u32; 4],
    /// Maximum clip values.
    pub maximum: [u32; 4],
}

/// Adaptive tone control register inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adaptive {
    /// LT, NS and ST.
    pub gains: [u8; 3],
    /// Enable single dither.
    pub dither: bool,
    /// Four-bit PL weights.
    pub weights: [u8; 2],
    /// Optional three-bit local weight.
    pub local: Option<u8>,
    /// Alternate local tone calculation.
    pub alternate: bool,
    /// Contrast mode.
    pub mode: u8,
    /// Enable postprocessing.
    pub post: bool,
    /// Minimum and maximum ten-bit tone levels.
    pub range: [u16; 2],
    /// Upgrade mode.
    pub upgrade: bool,
    /// Ambient light.
    pub ambient: u8,
    /// Backlight level.
    pub backlight: u8,
    /// Six-bit dimming step.
    pub step: u8,
    /// Scale mode.
    pub scale: u8,
    /// Two-bit thresholds.
    pub thresholds: [u8; 3],
    /// Ten-bit gain limit.
    pub limit: u16,
    /// Two-bit gain shift.
    pub shift: u8,
    /// Nine-bit dimming target.
    pub ratio: u16,
    /// Global tone settings.
    pub equalize: Option<Equalize>,
}

impl Adaptive {
    /// Validate the hardware fields, with no side effects.
    pub fn validate(&self) -> Result<()> {
        if self.weights.iter().any(|&n| n > 15)
            || self.local.is_some_and(|v| v > 7)
            || self.alternate && self.local.is_none()
            || self.mode > 3
            || self.range[0] > self.range[1]
            || self.range[1] > 1023
            || self.step > 63
            || self.scale > 3
            || self.thresholds.iter().any(|&n| n > 3)
            || self.limit > 1023
            || self.shift > 3
            || self.ratio > 511
            || self.equalize.is_some_and(|v| {
                v.step > 63
                    || v.weight > 511
                    || v.minimum.into_iter().zip(v.maximum).any(|(a, b)| a > b)
            })
        {
            return Err(BAD);
        }
        Ok(())
    }
    fn program(&self, m: &impl Mmio) {
        let [lt, ns, st] = self.gains;
        m.write(
            DQE_ATC_GAIN,
            u32::from_le_bytes([lt, ns, st, u8::from(self.dither)]),
        );
        let local = self.local.map_or(0, |v| {
            (1 << 24) | (u32::from(v) << 28) | (u32::from(self.alternate) << 31)
        });
        m.write(
            DQE_ATC_WEIGHT,
            u32::from(self.weights[0]) | u32::from(self.weights[1]) << 16 | local,
        );
        m.write(DQE_ATC_CTMODE, u32::from(self.mode));
        m.write(DQE_ATC_PPEN, u32::from(self.post));
        m.write(
            DQE_ATC_TDRMINMAX,
            u32::from(self.range[0])
                | (u32::from(self.range[1]) << 16)
                | (u32::from(self.upgrade) << 31),
        );
        m.write(DQE_ATC_AMBIENT_LIGHT, u32::from(self.ambient));
        m.write(DQE_ATC_BACK_LIGHT, u32::from(self.backlight));
        m.write(DQE_ATC_DSTEP, u32::from(self.step));
        m.write(DQE_ATC_SCALE_MODE, u32::from(self.scale));
        let [a, b, c] = self.thresholds.map(u32::from);
        m.write(DQE_ATC_THRESHOLD, a | (b << 2) | (c << 4));
        m.write(
            DQE_ATC_GAIN_LIMIT,
            u32::from(self.limit) | (u32::from(self.shift) << 16),
        );
        m.write(DQE_ATC_DIMMING_CONTROL, u32::from(self.ratio) << 16);
        if let Some(eq) = self.equalize {
            for (i, (min, max)) in eq.minimum.into_iter().zip(eq.maximum).enumerate() {
                m.write(DQE_ATC_HE_CLIP_MIN.at(i, 4), min);
                m.write(DQE_ATC_HE_CLIP_MAX.at(i, 4), max);
            }
            m.write(
                DQE_ATC_GT_CONTROL,
                1 | (u32::from(eq.weight) << 4) | (u32::from(eq.step) << 16),
            );
        } else {
            m.write(DQE_ATC_GT_CONTROL, 0);
        }
    }
}
/// Independent quality engine. Use a DQE-relative MMIO window for
/// direct histogram access or [Secure] for firmware-controlled access.
pub struct Dqe<M, H = M> {
    core: M,
    hist: H,
    configured: Rect,
    bounds: Rect,
}
impl<M: Mmio, H> Dqe<M, H> {
    /// Bind both handles without access.
    #[must_use]
    pub const fn new(core: M, hist: H) -> Self {
        Self {
            core,
            hist,
            configured: Rect::from_size(0, 0),
            bounds: Rect::from_size(0, 0),
        }
    }
    /// Set full picture dimensions and tone control divisors.
    pub fn configure(&mut self, width: u16, height: u16) -> Result<()> {
        let grid = Grid::calculate(width, height)?;
        self.size(width, height, Some(grid))?;
        self.configured = self.bounds;
        Ok(())
    }

    /// Retarget the configured DQE to a command-mode partial update
    /// without changing the tone-control grid. All histogram coordinates
    /// become local to the new area. Stage the pipeline shadow group with
    /// the corresponding DECON transaction and restore the full bounds
    /// when leaving partial update.
    /// linux: exynos_partial_set_size, dqe_reg_set_size.
    pub fn window(&mut self, region: Rect) -> Result<()> {
        if region.intersect(&self.configured) != Some(region) {
            return Err(Error::Invalid(Invalid::Region));
        }
        self.size(region.width() as u16, region.height() as u16, None)
    }

    fn size(&mut self, width: u16, height: u16, grid: Option<Grid>) -> Result<()> {
        let m = &self.core;
        read(m, DQE_TOP_VER)?;
        let size = u32::from(width) | (u32::from(height) << 16);
        m.write(DQE_TOP_IMG_SIZE, size);
        m.write(DQE_TOP_FRM_SIZE, size);
        m.write(DQE_TOP_FRM_PXL_NUM, u32::from(width) * u32::from(height));
        m.write(DQE_TOP_PARTIAL_START, 0);
        m.write(DQE_TOP_PARTIAL_CON, 0);
        if let Some(grid) = grid {
            m.write(DQE_ATC_PARTIAL_IBSI_P1, grid.primary);
            m.write(DQE_ATC_PARTIAL_IBSI_P2, grid.secondary);
            m.write(DQE_ATC_CDF_DIV, grid.cdf);
        }
        // Flush staged writes and check for a latched routing failure
        // before exposing the new picture bounds to histogram clients.
        read(m, DQE_TOP_VER)?;
        self.bounds = Rect::from_size(u32::from(width), u32::from(height));
        Ok(())
    }
    /// Set the two dithering stages and the round-corner input.
    pub fn output(
        &self,
        gamut: Option<Dither>,
        display: Option<Dither>,
        corner: bool,
    ) -> Result<()> {
        let a = gamut.map(Dither::word).transpose()?.unwrap_or(0);
        let b = display.map(Dither::word).transpose()?.unwrap_or(0);
        read(&self.core, DQE_TOP_VER)?;
        self.core.write(DQE_CGC_DITHER, a);
        self.core.write(DQE_DISP_DITHER, b);
        self.core.write(DQE_RCD, u32::from(corner));
        Ok(())
    }
    /// Stage a linear-light or gamma-space transform, or bypass it.
    pub fn matrix(&self, linear: bool, matrix: Option<&Matrix>) -> Result<()> {
        let (ctrl, coef, off) = if linear {
            (
                DQE_LINEAR_MATRIX_CON,
                DQE_LINEAR_MATRIX_COEFF0,
                DQE_LINEAR_MATRIX_OFFSET0,
            )
        } else {
            (
                DQE_GAMMA_MATRIX_CON,
                DQE_GAMMA_MATRIX_COEFF0,
                DQE_GAMMA_MATRIX_OFFSET0,
            )
        };
        read(&self.core, ctrl)?;
        if let Some(matrix) = matrix {
            let fits = |v: &i16| (-8192..8192).contains(v);
            if !matrix.offsets.iter().all(fits) || !linear && !matrix.coefficients.iter().all(fits)
            {
                return Err(BAD);
            }
            for (start, mask, data) in [
                (
                    coef,
                    if linear { 0xffff } else { 0x3fff },
                    matrix.coefficients.as_slice(),
                ),
                (off, 0x3fff, matrix.offsets.as_slice()),
            ] {
                for (i, pair) in data.chunks(2).enumerate() {
                    let field = |n: i16| u32::from(n.cast_unsigned()) & mask;
                    let hi = pair.get(1).copied().unwrap_or(0);
                    self.core
                        .write(start.at(i, 4), field(pair[0]) | (field(hi) << 16));
                }
            }
        }
        self.core.write(ctrl, u32::from(matrix.is_some()));
        Ok(())
    }
    /// Load the common degamma curve.
    pub fn degamma(&self, curve: Option<&Curve>) -> Result<()> {
        read(&self.core, DQE_DEGAMMA_CON)?;
        if let Some(c) = curve {
            if !c.valid() {
                return Err(BAD);
            }
            c.program(&self.core, DQE_DEGAMMA_POSX);
        }
        self.core.write(DQE_DEGAMMA_CON, u32::from(curve.is_some()));
        Ok(())
    }
    /// Program all three component curves for one of three output banks.
    pub fn regamma(&self, bank: u8, curves: Option<&[Curve; 3]>) -> Result<()> {
        let (ctrl, base) = match bank {
            0 => (DQE_REGAMMA0_CON, DQE_REGAMMA0_LUT),
            1 => (DQE_REGAMMA1_CON, DQE_REGAMMA1_LUT),
            2 => (DQE_REGAMMA2_CON, DQE_REGAMMA2_LUT),
            _ => return Err(BAD),
        };
        read(&self.core, ctrl)?;
        if let Some(curves) = curves {
            if !curves.iter().all(Curve::valid) {
                return Err(BAD);
            }
            for (i, c) in curves.iter().enumerate() {
                c.program(&self.core, base.at(i, 0x88));
            }
        }
        self.core.write(ctrl, u32::from(curves.is_some()));
        Ok(())
    }

    /// Configure adaptive tone control or bypass it.
    pub fn adaptive(&self, atc: Option<&Adaptive>) -> Result<()> {
        if let Some(atc) = atc {
            atc.validate()?;
            read(&self.core, DQE_TOP_VER)?;
            atc.program(&self.core);
        }
        update(&self.core, DQE_ATC_CONTROL, 1, u32::from(atc.is_some()))
    }
    /// Dimming ramp still running.
    pub fn dimming(&self) -> Result<bool> {
        Ok(read(&self.core, DQE_ATC_DIMMING_DONE_INTR)? & 1 != 0)
    }
    /// Save tone history before power collapse.
    pub fn save(&self, state: &mut [u32; 45]) -> Result<()> {
        for (i, value) in state.iter_mut().enumerate() {
            *value = self.core.read(DQE_TOP_LPD_ATC_CON.at(i, 4));
        }
        read(&self.core, DQE_TOP_VER)?;
        self.core.write(DQE_TOP_LPD_MODE_CONTROL, 0);
        Ok(())
    }
    /// Restore captured tone history after power resume.
    pub fn restore(&self, state: &[u32; 45]) -> Result<()> {
        read(&self.core, DQE_TOP_VER)?;
        self.core.write(DQE_TOP_LPD_MODE_CONTROL, 1);
        for (i, v) in state.iter().enumerate() {
            self.core.write(DQE_TOP_LPD_ATC_CON.at(i, 4), *v);
        }
        Ok(())
    }
    /// Recover the register windows or secure monitor after use.
    pub fn into_registers(self) -> (M, H) {
        (self.core, self.hist)
    }
}
