//! Samsung GDC image sizes and fixed-point scaler words.
//! See `camerapp_hw_gdc_update_scale_parameters`.
use crate::{Image, Invalid, Result, Revision, Target, Unsupported};
use blit::Rect;

/// Number of samples on either axis of the correction grid.
pub const EDGE: usize = 33;
/// Signed correction values per axis in row-major order.
pub const POINTS: usize = EDGE * EDGE;
/// A zero field can be shared across frames and both axes.
static IDENTITY: [u32; POINTS] = [0; POINTS];

/// Signed 24-bit displacement registers, optionally sign-extended.
/// Lens and stabilization calibration are supplied by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grid<'a> {
    /// Horizontal displacements.
    pub horizontal: &'a [u32; POINTS],
    /// Vertical displacements.
    pub vertical: &'a [u32; POINTS],
}
impl Grid<'_> {
    /// Reset all correction samples.
    pub const IDENTITY: Self = Self {
        horizontal: &IDENTITY,
        vertical: &IDENTITY,
    };
    /// A sample accepts raw two's complement or a sign-extended word.
    #[inline]
    #[must_use]
    pub const fn valid(sample: u32) -> bool {
        sample <= 0x00ff_ffff || sample >= 0xff80_0000
    }
    pub(crate) fn check(self) -> Result<()> {
        if self
            .horizontal
            .iter()
            .chain(self.vertical)
            .copied()
            .all(Self::valid)
        {
            Ok(())
        } else {
            Err(Invalid::Grid.into())
        }
    }
}

/// The grid's reference rectangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Warp<'a> {
    /// Equal size, uncropped image. Disable displacement and scaling.
    #[default]
    Bypass,
    /// Reference the original input size.
    Input(Grid<'a>),
    /// Reference the output size.
    Output(Grid<'a>),
}
impl<'a> Warp<'a> {
    #[inline]
    pub(crate) const fn grid(self) -> Grid<'a> {
        match self {
            Self::Bypass => Grid::IDENTITY,
            Self::Input(g) | Self::Output(g) => g,
        }
    }
    #[inline]
    pub(crate) const fn output(self) -> bool {
        matches!(self, Self::Output(_))
    }
}

/// Checked fixed-point geometry for a frame. All pairs are horizontal, vertical.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scale {
    /// Fractional coordinate multipliers.
    pub factors: [u32; 2],
    /// Additional fractional bits for each axis.
    pub shift: [u32; 2],
    /// Inverse scale, normalized to the virtual grid.
    pub inverse: [u32; 2],
    /// Centered crop in the warped image.
    pub offset: [u32; 2],
    /// Final step per output sample in Q13.
    pub step: [u32; 2],
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Axis {
    pub factor: u32,
    pub shift: u32,
    pub offset: u32,
    pub step: u32,
}
#[inline]
pub(crate) fn axis(
    input: u32,
    span: u32,
    out: u32,
    extent: u32,
    output_grid: bool,
) -> Result<Axis> {
    if input == 0
        || input > extent
        || out == 0
        || out > extent
        || span == 0
        || span > input
        || out > span * 2
    {
        return Err(Invalid::Scale.into());
    }
    let size = if output_grid { out } else { input };
    let mut image = size * 2;
    let mut shift = 7;
    while image <= extent && shift > 0 {
        image *= 2;
        shift -= 1;
    }
    let factor = (((extent << (8 + shift)) + size / 2) / size).min(0xffff);
    let offset = (span.saturating_sub(out) / 2) & !1;
    let step = 8192 * span.min(out) / out;
    Ok(Axis {
        factor,
        shift,
        offset,
        step,
    })
}

impl Scale {
    /// Check both surfaces, sub-sampling, crops, output route and scale.
    /// Does not inspect mappings or read displacement values.
    #[inline]
    pub fn new(
        revision: Revision,
        source: &Image,
        destination: &Target,
        warp: Warp<'_>,
    ) -> Result<Self> {
        let dst = destination.image();
        for i in [source, &dst] {
            i.check(16384, (2, 2)).map_err(|_| Invalid::Geometry)?;
            revision.dimensions(i.width, i.height)?;
        }
        let crop = source.crop;
        let width = crop.width();
        let height = crop.height();
        if dst.crop != Rect::from_size(dst.width, dst.height)
            || (matches!(warp, Warp::Bypass)
                && (crop != dst.crop || crop != Rect::from_size(source.width, source.height)))
        {
            return Err(Invalid::Geometry.into());
        }
        let input = source.format.pixel;
        let output = dst.format.pixel;
        if input.mono() != output.mono() || input.code().vertical() != output.code().vertical() {
            return Err(Unsupported::Sampling.into());
        }
        if let Target::Stream { format, .. } = destination
            && (!revision.wide() || format.compression.is_some() || format.pitch != [0; 2])
        {
            return Err(Unsupported::Stream.into());
        }
        let x = axis(source.width, width, dst.width, 16384, warp.output())?;
        let y = axis(source.height, height, dst.height, 12288, warp.output())?;
        Ok(Self {
            factors: [x.factor, y.factor],
            shift: [x.shift, y.shift],
            inverse: [source.width, (source.height * 8 + 3) / 6],
            offset: [x.offset, y.offset],
            step: [x.step, y.step],
        })
    }
}
