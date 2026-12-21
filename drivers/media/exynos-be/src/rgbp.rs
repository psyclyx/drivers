//! RGBP 1.1 live Bayer input, 4:2:2 conversion and Y detail.
//!
//! linux: `rgbp_hw_s_core`, `rgbp_hw_s_crop` and `rgbp_hw_s_decomp_iq`
//! in `is-hw-api-rgbp-v1_1.c` and `__is_hw_rgbp_set_size_regs` in
//! `is-hw-rgbp.c`. The ordinary bypass configuration still performs
//! demosaicing, RGB conversion and horizontal chroma decimation.

mod shading;
use crate::{
    Detail, Invalid, Output, Result, Size, Table,
    dma::{Channels, Resolver},
    program::{fifo, paths},
    regs::rgbp as r,
    tuning,
};
use blit::{Access, Address};
use hw::Reg;
use pablo_cmdq::{self as q, Paths, Sink};
pub use shading::{Grid, Shading};

pub(crate) const GATES: &[Reg<u32>] = &[
    r::REPLAY,
    r::REPLAY.at(1, 0x200),
    r::DETAIL,
    r::FLAGS,
    r::WRITE,
    r::WRITE.at(1, 0x200),
    r::REPLACE,
    r::REPLACE.at(1, 0x200),
];

/// Bayer sites in a 2×2 cell, in is-common-enum.h order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Order {
    /// G R over B G.
    Grbg = 0,
    /// R G over G B.
    Rggb = 1,
    /// B G over G R.
    Bggr = 2,
    /// G B over R G.
    Gbrg = 3,
}
impl Order {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Grbg,
            1 => Self::Rggb,
            2 => Self::Bggr,
            3 => Self::Gbrg,
            _ => return None,
        })
    }
}

/// Full-frame Bayer to YUV conversion, optionally retaining luma detail.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Extent at the Bayer input.
    pub source: Size,
    /// Extent on the live path and any YUV writeback.
    pub target: Size,
    /// Bayer color order at the upper left of the supplied raster.
    pub order: Order,
    /// Live stream, YUV writeback or both.
    pub output: Output,
    /// Single linear detail-plane allocation. A live, reduced output
    /// and an externally armed one-line VOTF service are required.
    pub detail: Option<Address>,
    /// Optional calibrated lens shading coordinates and enable.
    pub shading: Option<Shading>,
}

impl Frame {
    /// Convert the input at native resolution.
    #[must_use]
    pub const fn new(size: Size, order: Order, output: Output) -> Self {
        Self {
            source: size,
            target: size,
            order,
            output,
            detail: None,
            shading: None,
        }
    }

    /// Validate the common raster shape and the active detail route.
    pub fn detail_shape(self) -> Result<Option<Detail>> {
        if self.detail.is_none() {
            return Ok(None);
        }
        if !self.output.live() {
            return Err(Invalid::Route.into());
        }
        let shape = Detail::new(self.target.dimensions(), self.source.dimensions())
            .ok_or(Invalid::Scale)?;
        Ok(Some(shape))
    }

    /// Horizontal and vertical input steps for the low-resolution path.
    pub fn steps(self) -> Result<[u32; 2]> {
        let [w, h] = self.source.dimensions();
        let [x, y] = self.target.dimensions();
        if x > w || y > h || w > x * 4 || h > y * 4 {
            return Err(Invalid::Scale.into());
        }
        Ok(self.ratios())
    }

    const fn ratios(self) -> [u32; 2] {
        let [w, h] = self.source.dimensions();
        let [x, y] = self.target.dimensions();
        [step(w, x), step(h, y)]
    }

    pub(crate) fn bind(&self, channels: &mut Channels, plan: &mut impl Resolver) -> Result<Paths> {
        self.steps()?;
        if let (Some(at), Some(detail)) = (self.detail, self.detail_shape()?) {
            channels.detail(plan, at, detail)?;
        }
        if let Some(image) = self.output.image() {
            channels.pair(plan, r::WRITE, self.target, image, Access::Write)?;
        }
        Ok(paths(true, self.output.live()))
    }

    pub(crate) fn program(&self, out: &mut impl Sink, tables: &[Table<'_>]) -> q::Result<()> {
        let live = self.output.live();
        fifo(out, true, live, 0x19, 0x38, 45)?;
        let source = self.source.packed();
        let target = self.target.packed();
        out.consecutive(r::SIZE, &[source, target])?;
        out.write(r::MUX, 0)?;
        out.write(r::DEMUX, 0x303)?;
        out.write(r::SATURATION, 0)?;
        out.write(r::HBLANK, 45)?;
        out.consecutive(r::LIVE_CROP, &[1, 0, source])?;
        out.consecutive(
            r::DMA_CROP,
            &[0x0101_0101, 0, target, 0, target, 0, target, 0, source],
        )?;
        out.write(r::SBWC, 0)?;

        for reg in [
            r::DNS_BYPASS,
            r::TETRA_BYPASS,
            r::SHADING_BYPASS,
            r::GAMMA_BYPASS,
            r::TONE_BYPASS,
            r::SAT_BYPASS,
            r::CCM_BYPASS,
            r::LOW_BYPASS,
            r::HIGH_BYPASS,
        ] {
            out.write(reg, 1)?;
        }
        let detail = self.detail.is_some();
        if detail {
            // Unity reconstruction before any optional per-sensor tuning.
            out.consecutive(r::WEIGHT, &[256; 3])?;
            out.consecutive(r::GAIN, &[256; 7])?;
            out.write(r::CORING, 4095)?;
            out.write(r::LIMIT, 0x0fff_0fff)?;
        }
        tuning::emit(out, tables)?;

        out.write(r::PATTERN, 0)?;
        out.consecutive(r::DTP_SIZE, &self.source.dimensions())?;
        for reg in [r::DTP_ORDER, r::DNS_ORDER, r::DEMOSAIC_ORDER, r::SAT_ORDER] {
            out.write(reg, self.order as u32)?;
        }
        for reg in [r::DEMOSAIC_BYPASS, r::COLOR_BYPASS, r::SUBSAMPLE_BYPASS] {
            out.write(reg, 0)?;
        }
        let bypass = if self.source == self.target { 0x101 } else { 0 };
        out.consecutive(r::SCALER, &[bypass, 1 << 24, 0, 0])?;
        let [horizontal, vertical] = self.ratios();
        out.consecutive(r::REDUCE, &[target, horizontal, vertical])?;
        if detail {
            let [w, h] = self.source.dimensions();
            let [x, y] = self.target.dimensions();
            out.consecutive(r::RESTORE, &[source, step(x, w), step(y, h)])?;
            out.write(r::DECOMP_SIZE, self.source.reversed())?;
        }
        out.write(r::EXPAND, u32::from(detail))?;
        out.write(r::DECOMP_BYPASS, u32::from(!detail))
    }
}
const fn step(from: u32, to: u32) -> u32 {
    (((from as u64) << 20) / to as u64) as u32
}
