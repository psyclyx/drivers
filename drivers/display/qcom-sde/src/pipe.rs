//! Source surface processing, smart DMA, QSEED3 Lite and CSC10.
//! linux: sde_hw_sspp.c, sde_hw_util.c, sde_plane.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    format::{Layout, Memory, Packing, layer_error},
    regs::{
        CSC_MATRIX, CSC_POST_BIAS, CSC_POST_CLAMP, CSC_PRE_BIAS, CSC_PRE_CLAMP, QSEED3_DST_SIZE,
        QSEED3_OP_MODE, QSEED3_PHASE_INIT_Y_H, QSEED3_PHASE_STEP_Y_H, QSEED3_PRELOAD,
        QSEED3_SRC_SIZE_UV, QSEED3_SRC_SIZE_Y_RGB_A, SSPP_CDP_CNTL, SSPP_CDP_CNTL_REC1,
        SSPP_CREQ_LUT_0, SSPP_CREQ_LUT_1, SSPP_DANGER_LUT, SSPP_DECIMATION_CONFIG,
        SSPP_EXCL_REC_CTL, SSPP_EXCL_REC_SIZE, SSPP_EXCL_REC_SIZE_REC1, SSPP_EXCL_REC_XY,
        SSPP_EXCL_REC_XY_REC1, SSPP_FETCH_CONFIG, SSPP_MULTIRECT_OPMODE, SSPP_OUT_SIZE,
        SSPP_OUT_SIZE_REC1, SSPP_OUT_XY, SSPP_OUT_XY_REC1, SSPP_QOS_CTRL, SSPP_SAFE_LUT,
        SSPP_SRC_FORMAT, SSPP_SRC_FORMAT_REC1, SSPP_SRC_OP_MODE, SSPP_SRC_OP_MODE_REC1,
        SSPP_SRC_SIZE, SSPP_SRC_SIZE_REC1, SSPP_SRC_UNPACK_PATTERN, SSPP_SRC_UNPACK_PATTERN_REC1,
        SSPP_SRC_XY, SSPP_SRC_XY_REC1, SSPP_SRC_YSTRIDE0, SSPP_SRC_YSTRIDE1, SSPP_SRC0_ADDR,
        SSPP_SRC1_ADDR, SSPP_SRC2_ADDR, SSPP_SRC3_ADDR, SSPP_SW_PIX_EXT_C0_LR,
        SSPP_SW_PIX_EXT_C0_REQ_PIXELS, SSPP_SW_PIX_EXT_C0_TB, SSPP_SW_PIX_EXT_C1C2_LR,
        SSPP_SW_PIX_EXT_C1C2_REQ_PIXELS, SSPP_SW_PIX_EXT_C1C2_TB, SSPP_SW_PIX_EXT_C3_LR,
        SSPP_SW_PIX_EXT_C3_REQ_PIXELS, SSPP_SW_PIX_EXT_C3_TB, SSPP_UBWC_ERROR_STATUS,
        SSPP_UBWC_STATIC_CTRL, SSPP_VIG_CSC_10_OP_MODE,
    },
};
use dsi::handoff::Setup;
use hw::Mmio;
use scanout::{Blend, Layer, Matrix, Range, Rect};

/// Source port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pipe {
    /// Video and graphics with scaling and color conversion.
    Vig,
    /// Graphics only.
    Dma,
}

impl Pipe {
    /// Maximum crop width, before the scaler.
    #[must_use]
    pub const fn width(self) -> u32 {
        match self {
            Self::Vig => 4096,
            Self::Dma => 2160,
        }
    }
    pub(crate) const fn offset(self) -> usize {
        self as usize * 0x20000
    }
}

/// A layer assigned to a physical pipe and mixer stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plane<'a> {
    /// Fetch engine.
    pub pipe: Pipe,
    /// Image, transform and geometry.
    pub layer: &'a Layer,
    /// Allocation modifier.
    pub layout: Layout,
    /// Base at zero, then stages one through four.
    pub stage: u8,
    /// Porter-Duff factors.
    pub blend: Blend,
    /// Occluded RGB area in source coordinates.
    pub exclude: Option<Rect>,
    /// UBWC constant alpha optimization.
    pub constant_alpha: bool,
}

impl<'a> Plane<'a> {
    /// An uncompressed, opaque input.
    #[must_use]
    pub const fn new(pipe: Pipe, layer: &'a Layer, stage: u8) -> Self {
        Self {
            pipe,
            layer,
            stage,
            layout: Layout::Linear,
            blend: Blend::OPAQUE,
            exclude: None,
            constant_alpha: false,
        }
    }
    fn scaled(self) -> bool {
        let l = self.layer;
        l.src.width() != l.dst.width() || l.src.height() != l.dst.height()
    }
    pub(crate) fn check(self, bounds: Rect) -> Result<()> {
        let l = self.layer;
        let f = l.image.format;
        if l.transform.rotate || self.pipe == Pipe::Dma && (f.yuv() || self.scaled()) {
            return Err(Error::Unsupported(Unsupported::Pipe));
        }
        l.check(bounds, 20, 4).map_err(layer_error)?;
        if l.src.width() > self.pipe.width()
            || l.src.x2 > 0x3fff
            || l.src.y2 > 0x3fff
            || self
                .exclude
                .is_some_and(|r| f.yuv() || l.src.intersect(&r) != Some(r))
        {
            return Err(Error::Invalid(Invalid::Geometry));
        }
        if (self.scaled() || f.yuv()) && l.src.width() > 2560 {
            return Err(Error::Invalid(Invalid::Scaler));
        }
        if f.yuv() && l.matrix == Matrix::DciP3 {
            return Err(Error::Unsupported(Unsupported::Format));
        }
        Memory::calculate(&l.image, self.layout)?;
        Packing::calculate(f, self.layout)?;
        Ok(())
    }
}

/// Smart DMA fetch strategy for two independently placed RGB surfaces.
/// Call after validating the individual layers.
pub fn multirect(first: Plane<'_>, second: Plane<'_>) -> Result<Multirect> {
    if first.pipe != second.pipe
        || [first, second]
            .iter()
            .any(|p| p.scaled() || p.layer.image.format.yuv() || p.layer.transform.rotate)
    {
        return Err(Error::Invalid(Invalid::Multirect));
    }
    let width = first.pipe.width();
    if [first, second].iter().all(|p| {
        p.layer.src.width()
            <= if p.layout.compressed() {
                width / 2
            } else {
                width
            }
    }) {
        Ok(Multirect::Parallel)
    } else {
        // Two RGB macro-tile rows are needed to drain the first fetch.
        let a = first.layer.dst;
        let b = second.layer.dst;
        if a.y2.checked_add(8).is_some_and(|y| y <= b.y1)
            || b.y2.checked_add(8).is_some_and(|y| y <= a.y1)
        {
            Ok(Multirect::TimeDivision)
        } else {
            Err(Error::Invalid(Invalid::Multirect))
        }
    }
}
/// One smart DMA pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Multirect {
    /// Parallel fetch.
    Parallel,
    /// Drain the first rectangle before reusing the line buffer.
    TimeDivision,
}

pub(crate) const fn size(r: Rect) -> u32 {
    r.width() | (r.height() << 16)
}
pub(crate) const fn origin(r: Rect) -> u32 {
    r.x1.cast_unsigned() | (r.y1.cast_unsigned() << 16)
}

/// QSEED3 Lite bilinear scaling parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scaler {
    /// Q21 phase steps for Y/RGB and UV.
    pub phase: [u32; 4],
    /// Luma or RGB fetch dimensions.
    pub luma: u32,
    /// Chroma fetch dimensions.
    pub chroma: u32,
    /// Destination dimensions.
    pub output: u32,
    /// Format and filter selections.
    pub op: u32,
}

impl Scaler {
    /// Use chroma resampling even with a unity luma ratio.
    pub fn calculate(layer: &Layer) -> Result<Self> {
        let format = layer.image.format;
        let (dx, dy) = format.subsampling();
        let (width, height) = (layer.src.width(), layer.src.height());
        let (out_width, out_height) = (layer.dst.width(), layer.dst.height());
        if [width, height, out_width, out_height]
            .iter()
            .any(|&n| n == 0 || n > 0x3fff)
            || width > out_width * 4
            || height > out_height * 4
            || width * 20 < out_width
            || height * 20 < out_height
        {
            return Err(Error::Invalid(Invalid::Scaler));
        }
        let (x, y) = (
            ((u64::from(width) << 21) / u64::from(out_width)) as u32,
            ((u64::from(height) << 21) / u64::from(out_height)) as u32,
        );
        let packing = Packing::calculate(format, Layout::Linear)?;
        let mut op = (!packing.format) & (1 << 14);
        let enable = format.yuv() || width != out_width || height != out_height;
        if enable {
            op |= 1 | (3 << 16) | (1 << 31);
        }
        if format.yuv() {
            op |= (1 << 12) | (3 << 24);
        }
        if format.alpha() {
            op |= 1 << 10;
            if enable {
                op |= 1 << 29;
            }
        }
        Ok(Self {
            phase: [x, y, x / dx, y / dy],
            luma: size(layer.src),
            chroma: (width / dx) | ((height / dy) << 16),
            output: size(layer.dst),
            op,
        })
    }
    fn write(self, m: &Setup<impl Mmio>) -> Result<()> {
        if self.op & 1 != 0 {
            for (i, step) in self.phase.into_iter().enumerate() {
                m.write(QSEED3_PHASE_INIT_Y_H.at(i, 4), 0)?;
                m.write(QSEED3_PHASE_STEP_Y_H.at(i, 4), step)?;
            }
            m.write(QSEED3_PRELOAD, 0x0204_0204)?;
            m.write(QSEED3_SRC_SIZE_Y_RGB_A, self.luma)?;
            m.write(QSEED3_SRC_SIZE_UV, self.chroma)?;
            m.write(QSEED3_DST_SIZE, self.output)?;
        }
        m.write(QSEED3_OP_MODE, self.op)?;
        Ok(())
    }
}

fn csc(m: &Setup<impl Mmio>, l: &Layer) -> Result<()> {
    if !l.image.format.yuv() {
        m.write(SSPP_VIG_CSC_10_OP_MODE, 0)?;
        return Ok(());
    }
    // Q3.9. The 601 limited row matches the hardware bring-up table.
    let [y, rv, gu, gv, bu]: [i16; 5] = match (l.matrix, l.range) {
        (Matrix::Bt601, Range::Limited) => [596, 817, -201, -416, 1033],
        (Matrix::Bt601, Range::Full) => [512, 718, -176, -366, 907],
        (Matrix::Bt709, Range::Limited) => [596, 918, -109, -273, 1082],
        (Matrix::Bt709, Range::Full) => [512, 806, -96, -240, 950],
        (Matrix::Bt2020 | Matrix::DciP3, Range::Limited) => [596, 860, -96, -333, 1097],
        (Matrix::Bt2020 | Matrix::DciP3, Range::Full) => [512, 755, -84, -293, 963],
    };
    let c = |v: i16| u32::from(v.cast_unsigned()) & 0x1fff;
    for (i, (a, b)) in [(y, 0), (rv, y), (gu, gv), (y, bu), (0, 0)]
        .into_iter()
        .enumerate()
    {
        m.write(CSC_MATRIX.at(i, 4), c(a) | (c(b) << 16))?;
    }
    let limited = l.range == Range::Limited;
    for i in 0..3 {
        let clamp = if limited {
            (64 << 16) | if i == 0 { 940 } else { 960 }
        } else {
            1023
        };
        m.write(CSC_PRE_CLAMP.at(i, 4), clamp)?;
        m.write(CSC_POST_CLAMP.at(i, 4), 1023)?;
        m.write(
            CSC_PRE_BIAS.at(i, 4),
            if i != 0 {
                0xfe00
            } else if limited {
                0xffc0
            } else {
                0
            },
        )?;
        m.write(CSC_POST_BIAS.at(i, 4), 0)?;
    }
    m.write(SSPP_VIG_CSC_10_OP_MODE, 3)?;
    Ok(())
}

fn pixel_extension(m: &Setup<impl Mmio>, s: Scaler) -> Result<()> {
    for (lr, tb, pix, n) in [
        (
            SSPP_SW_PIX_EXT_C0_LR,
            SSPP_SW_PIX_EXT_C0_TB,
            SSPP_SW_PIX_EXT_C0_REQ_PIXELS,
            s.luma,
        ),
        (
            SSPP_SW_PIX_EXT_C1C2_LR,
            SSPP_SW_PIX_EXT_C1C2_TB,
            SSPP_SW_PIX_EXT_C1C2_REQ_PIXELS,
            s.chroma,
        ),
        (
            SSPP_SW_PIX_EXT_C3_LR,
            SSPP_SW_PIX_EXT_C3_TB,
            SSPP_SW_PIX_EXT_C3_REQ_PIXELS,
            s.luma,
        ),
    ] {
        m.write(lr, 0)?;
        m.write(tb, 0)?;
        m.write(pix, n)?;
    }
    Ok(())
}

fn rectangle(m: &Setup<impl Mmio>, p: Plane<'_>, second: bool) -> Result<Memory> {
    let (src, sxy, dst, dxy, fmt, pattern, op, cdp, ex, exy) = if second {
        (
            SSPP_SRC_SIZE_REC1,
            SSPP_SRC_XY_REC1,
            SSPP_OUT_SIZE_REC1,
            SSPP_OUT_XY_REC1,
            SSPP_SRC_FORMAT_REC1,
            SSPP_SRC_UNPACK_PATTERN_REC1,
            SSPP_SRC_OP_MODE_REC1,
            SSPP_CDP_CNTL_REC1,
            SSPP_EXCL_REC_SIZE_REC1,
            SSPP_EXCL_REC_XY_REC1,
        )
    } else {
        (
            SSPP_SRC_SIZE,
            SSPP_SRC_XY,
            SSPP_OUT_SIZE,
            SSPP_OUT_XY,
            SSPP_SRC_FORMAT,
            SSPP_SRC_UNPACK_PATTERN,
            SSPP_SRC_OP_MODE,
            SSPP_CDP_CNTL,
            SSPP_EXCL_REC_SIZE,
            SSPP_EXCL_REC_XY,
        )
    };
    let l = p.layer;
    let pack = Packing::calculate(l.image.format, p.layout)?;
    let memory = Memory::calculate(&l.image, p.layout)?;
    m.write(src, size(l.src))?;
    m.write(sxy, origin(l.src))?;
    m.write(dst, size(l.dst))?;
    m.write(dxy, origin(l.dst))?;
    m.write(fmt, pack.format)?;
    m.write(pattern, pack.unpack)?;
    let ubwc = u32::from(p.layout.compressed());
    m.write(
        op,
        (1 << 31)
            | ubwc
            | (u32::from(l.transform.reflect_x) << 13)
            | (u32::from(l.transform.reflect_y) << 14),
    )?;
    m.write(
        cdp,
        9 | (ubwc << 1) | (u32::from(p.layout != Layout::Linear) << 2),
    )?;
    if let Some(e) = p.exclude {
        m.write(ex, size(e))?;
        m.write(exy, origin(e))?;
    }
    Ok(memory)
}

// holi-sde-common.dtsi, real-time clients. The high refresh table
// changes both the safe threshold and the request priority curve.
fn quality(m: &Setup<impl Mmio>, high: bool, scaling: bool) -> Result<()> {
    let (upper, lower) = match (high, scaling) {
        (false, false) => (0x0011_2233, 0x4455_6677),
        (false, true) => (0x0011_2233, 0x6677_7777),
        (true, false) => (0x0011_2234, 0x4556_6777),
        (true, true) => (0x0011_2236, 0x6777_7777),
    };
    m.write(SSPP_DANGER_LUT, if high { 0x3ffff } else { 0xffff })?;
    m.write(SSPP_SAFE_LUT, if high { 0xfe00 } else { 0xff00 })?;
    m.write(SSPP_CREQ_LUT_0, lower)?;
    m.write(SSPP_CREQ_LUT_1, upper)?;
    m.write(SSPP_QOS_CTRL, 1)?;
    Ok(())
}
pub(crate) fn program(
    m: &Setup<impl Mmio>,
    first: Plane<'_>,
    second: Option<Plane<'_>>,
    bank: u8,
    high: bool,
) -> Result<()> {
    let pipe = first.pipe;
    let s = Scaler::calculate(first.layer)?;
    let m = &m.window(pipe.offset());
    let mut addresses = rectangle(m, first, false)?;
    let mut excl = u32::from(first.exclude.is_some());
    let mut alpha = first.constant_alpha;
    let mut mode = 0;
    if let Some(p) = second {
        mode = match multirect(first, p)? {
            Multirect::Parallel => 3,
            Multirect::TimeDivision => 7,
        };
        let other = rectangle(m, p, true)?;
        excl |= u32::from(p.exclude.is_some()) << 1;
        alpha &= p.constant_alpha;
        for i in 0..2 {
            addresses.strides[i] |= other.strides[i] << 16;
            addresses.addresses[i * 2 + 1] = other.addresses[i * 2];
        }
    }
    m.write(SSPP_MULTIRECT_OPMODE, mode)?;
    m.write(SSPP_EXCL_REC_CTL, excl)?;
    m.transient(SSPP_UBWC_ERROR_STATUS, 1 << 31);
    m.write(SSPP_FETCH_CONFIG, 0x87 | (u32::from(bank) << 18))?;
    m.write(
        SSPP_UBWC_STATIC_CTRL,
        6 | (u32::from(bank) << 4) | (u32::from(alpha) << 31),
    )?;
    m.write(SSPP_SRC_YSTRIDE0, addresses.strides[0])?;
    m.write(SSPP_SRC_YSTRIDE1, addresses.strides[1])?;
    for (reg, addr) in [
        SSPP_SRC0_ADDR,
        SSPP_SRC1_ADDR,
        SSPP_SRC2_ADDR,
        SSPP_SRC3_ADDR,
    ]
    .into_iter()
    .zip(addresses.addresses)
    {
        m.write(reg, addr)?;
    }
    pixel_extension(m, s)?;
    if pipe == Pipe::Vig {
        m.write(SSPP_DECIMATION_CONFIG, 0)?;
        s.write(m)?;
        csc(m, first.layer)?;
    }
    quality(m, high, s.op & 1 != 0)?;
    Ok(())
}
