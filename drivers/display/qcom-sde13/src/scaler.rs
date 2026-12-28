//! Scaler and color conversion of the video pipes.
//! linux: `_sde_plane_setup_scaler3` and `_sde_plane_setup_csc` in
//! sde_plane.c, `sde_hw_setup_scaler3` and `sde_hw_csc_setup` in
//! sde_hw_util.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    format::{Layout, Packing},
    pipe::size,
    regs::{
        PIPE, VIG_CSC_10_OP_MODE, VIG_CSC_COEFF_0, VIG_CSC_COEFF_1, VIG_CSC_COEFF_2,
        VIG_CSC_COEFF_3, VIG_CSC_COEFF_4, VIG_CSC_POST_BIAS_0, VIG_CSC_POST_BIAS_1,
        VIG_CSC_POST_BIAS_2, VIG_CSC_POST_CLAMP_0, VIG_CSC_POST_CLAMP_1, VIG_CSC_POST_CLAMP_2,
        VIG_CSC_PRE_BIAS_0, VIG_CSC_PRE_BIAS_1, VIG_CSC_PRE_BIAS_2, VIG_CSC_PRE_CLAMP_0,
        VIG_CSC_PRE_CLAMP_1, VIG_CSC_PRE_CLAMP_2, VIG_QSEED3_DE_LPF_BLEND, VIG_QSEED3_DST_SIZE,
        VIG_QSEED3_OP_MODE, VIG_QSEED3_PHASE_INIT_UV_H, VIG_QSEED3_PHASE_INIT_UV_V,
        VIG_QSEED3_PHASE_INIT_Y_H, VIG_QSEED3_PHASE_INIT_Y_V, VIG_QSEED3_PHASE_STEP_UV_H,
        VIG_QSEED3_PHASE_STEP_UV_V, VIG_QSEED3_PHASE_STEP_Y_H, VIG_QSEED3_PHASE_STEP_Y_V,
        VIG_QSEED3_PRELOAD, VIG_QSEED3_SRC_SIZE_UV, VIG_QSEED3_SRC_SIZE_Y_RGB_A,
    },
};
use hw::Mmio;
use scanout::{Layer, Matrix, Range};

/// Most output pixels per source pixel. linux: MAX_UPSCALE_RATIO.
pub const MAX_UP: u32 = 20;
/// Most source pixels per output pixel. linux: MAX_DOWNSCALE_RATIO.
pub const MAX_DOWN: u32 = 4;
/// Fraction bits of a phase step. linux: PHASE_STEP_SHIFT.
pub const PHASE: u32 = 21;

/// Bilinear scaling of one layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scaler {
    /// Source distance of two outputs: luma or RGB columns and lines, then
    /// chroma columns and lines.
    pub steps: [u32; 4],
    /// Luma or RGB source dimensions.
    pub luma: u32,
    /// Chroma source dimensions.
    pub chroma: u32,
    /// Output dimensions.
    pub output: u32,
    /// Enable, filters and component depth.
    pub op: u32,
}
impl Scaler {
    /// Scaler on, bit 0 of the mode.
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.op & 1 != 0
    }
    /// YUV always takes this path, for its chroma. The layer was checked
    /// against the scale limits.
    pub fn calculate(layer: &Layer) -> Result<Self> {
        let format = layer.image.format;
        let (dx, dy) = format.subsampling();
        let (src, dst) = (layer.src, layer.dst);
        let (width, height) = (src.width(), src.height());
        let (Some(x), Some(y)) = (step(width, dst.width()), step(height, dst.height())) else {
            return Err(Error::Invalid(Invalid::Layer(scanout::Invalid::Scale)));
        };
        let deep = Packing::calculate(format, Layout::Linear)?.format >> 14 & 1;
        let enable = format.yuv() || width != dst.width() || height != dst.height();
        let mut op = (deep ^ 1) << 14 | u32::from(format.alpha()) << 10;
        if enable {
            // Bilinear with the default blend, and bilinear alpha.
            op |= 1 | 3 << 16 | 1 << 31 | u32::from(format.alpha()) << 29;
        }
        if format.yuv() {
            op |= 1 << 12 | 3 << 24;
        }
        Ok(Self {
            steps: [x, y, x / dx, y / dy],
            luma: size(src),
            chroma: (width / dx) | (height / dy) << 16,
            output: size(dst),
            op,
        })
    }
    pub(crate) fn write(&self, m: &impl Mmio, i: usize) {
        let w = |r: hw::Reg<u32>, v: u32| m.write(r.at(i, PIPE), v);
        if self.enabled() {
            for r in [
                VIG_QSEED3_PHASE_INIT_Y_H,
                VIG_QSEED3_PHASE_INIT_Y_V,
                VIG_QSEED3_PHASE_INIT_UV_H,
                VIG_QSEED3_PHASE_INIT_UV_V,
            ] {
                w(r, 0);
            }
            for (r, v) in [
                VIG_QSEED3_PHASE_STEP_Y_H,
                VIG_QSEED3_PHASE_STEP_Y_V,
                VIG_QSEED3_PHASE_STEP_UV_H,
                VIG_QSEED3_PHASE_STEP_UV_V,
            ]
            .into_iter()
            .zip(self.steps)
            {
                w(r, v);
            }
            // Four columns and two lines, luma and chroma.
            w(VIG_QSEED3_PRELOAD, 0x0204_0204);
            w(VIG_QSEED3_SRC_SIZE_Y_RGB_A, self.luma);
            w(VIG_QSEED3_SRC_SIZE_UV, self.chroma);
            w(VIG_QSEED3_DST_SIZE, self.output);
            // linux: QSEED5_DEFAULT_DE_LPF_BLEND.
            w(VIG_QSEED3_DE_LPF_BLEND, 0x3ff0_0000);
        }
        w(VIG_QSEED3_OP_MODE, self.op);
    }
}
/// Phase step within the limits.
pub(crate) fn step(src: u32, dst: u32) -> Option<u32> {
    // linux: MAX_IMG_WIDTH and MAX_IMG_HEIGHT.
    let sizes = 1..=0x3fff;
    if !sizes.contains(&src) || !sizes.contains(&dst) || src > dst * MAX_DOWN || dst > src * MAX_UP
    {
        return None;
    }
    Some(((u64::from(src) << PHASE) / u64::from(dst)) as u32)
}

/// Color conversion to full-range RGB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Conversion {
    /// Rows for red, green and blue over Y, Cb and Cr, with nine fraction
    /// bits.
    pub matrix: [i16; 9],
    /// Lowest and highest input of each component.
    pub input: [[u16; 2]; 3],
    /// Added to each component first.
    pub offset: [i16; 3],
}
impl Conversion {
    /// The row for limited BT.601 is the table of Linux. The others follow
    /// from the luma weights of the standards, as Linux takes them from
    /// user space.
    pub fn calculate(matrix: Matrix, range: Range) -> Result<Self> {
        let limited = range == Range::Limited;
        let [y, rv, gu, gv, bu] = match (matrix, limited) {
            (Matrix::Bt601, true) => [596, 817, -201, -416, 1033],
            (Matrix::Bt601, false) => [512, 718, -176, -366, 907],
            (Matrix::Bt709, true) => [596, 918, -109, -273, 1082],
            (Matrix::Bt709, false) => [512, 806, -96, -240, 950],
            (Matrix::Bt2020, true) => [596, 860, -96, -333, 1097],
            (Matrix::Bt2020, false) => [512, 755, -84, -293, 963],
            (Matrix::DciP3, _) => return Err(Error::Unsupported(Unsupported::Format)),
        };
        Ok(Self {
            matrix: [y, 0, rv, y, gu, gv, y, bu, 0],
            input: if limited {
                [[64, 940], [64, 960], [64, 960]]
            } else {
                [[0, 1023]; 3]
            },
            offset: [if limited { -64 } else { 0 }, -512, -512],
        })
    }
    pub(crate) fn write(&self, m: &impl Mmio, i: usize) {
        let w = |r: hw::Reg<u32>, v: u32| m.write(r.at(i, PIPE), v);
        let c = |n: usize| {
            let v = self.matrix.get(n).copied().unwrap_or(0);
            u32::from(v.cast_unsigned()) & 0x1fff
        };
        for (n, r) in [
            VIG_CSC_COEFF_0,
            VIG_CSC_COEFF_1,
            VIG_CSC_COEFF_2,
            VIG_CSC_COEFF_3,
            VIG_CSC_COEFF_4,
        ]
        .into_iter()
        .enumerate()
        {
            w(r, c(2 * n) | c(2 * n + 1) << 16);
        }
        for (r, [low, high]) in [
            VIG_CSC_PRE_CLAMP_0,
            VIG_CSC_PRE_CLAMP_1,
            VIG_CSC_PRE_CLAMP_2,
        ]
        .into_iter()
        .zip(self.input)
        {
            w(r, u32::from(low) << 16 | u32::from(high));
        }
        for (r, v) in [VIG_CSC_PRE_BIAS_0, VIG_CSC_PRE_BIAS_1, VIG_CSC_PRE_BIAS_2]
            .into_iter()
            .zip(self.offset)
        {
            w(r, u32::from(v.cast_unsigned()));
        }
        for r in [
            VIG_CSC_POST_CLAMP_0,
            VIG_CSC_POST_CLAMP_1,
            VIG_CSC_POST_CLAMP_2,
        ] {
            w(r, 1023);
        }
        for r in [
            VIG_CSC_POST_BIAS_0,
            VIG_CSC_POST_BIAS_1,
            VIG_CSC_POST_BIAS_2,
        ] {
            w(r, 0);
        }
    }
}

/// Program both stages of video pipe `i`.
pub(crate) fn program(m: &impl Mmio, i: usize, l: &Layer) -> Result<Scaler> {
    let scaler = Scaler::calculate(l)?;
    scaler.write(m, i);
    let yuv = l.image.format.yuv();
    if yuv {
        Conversion::calculate(l.matrix, l.range)?.write(m, i);
    }
    // Enable and YUV input. linux: VIG_CSC_10_EN, VIG_CSC_10_SRC_DATAFMT.
    m.write(VIG_CSC_10_OP_MODE.at(i, PIPE), u32::from(yuv) * 3);
    Ok(scaler)
}
