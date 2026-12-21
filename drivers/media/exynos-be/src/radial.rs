//! Per-frame spatial calibration shared by Bayer noise reduction,
//! temporal mixing, sharpening and YUV noise reduction.
//!
//! linux: `rgbp_hw_s_dns_size`, `mcfp_hw_s_mixer_size`,
//! `yuvp_hw_s_yuvnr_size` and `yuvp_hw_s_sharpen_size`. Integer
//! divisions retain the documented order at both crop stages.

use crate::{
    Block, Invalid, Result, Size,
    regs::{mcfp as m, rgbp as r, yuvp as y},
};
use pablo_cmdq::{self as q, Sink};

/// Geometry along one sensor axis. Ratios use thousandths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Axis {
    /// Native photosites.
    pub extent: u16,
    /// Offset after sensor binning.
    pub sensor_crop: u16,
    /// Native photosites per sensor output sample × 1000.
    pub sensor_binning: u16,
    /// Optical samples per Bayer-downsampler output × 1000.
    pub bns_binning: u16,
    /// Offset within the downsampled image.
    pub crop_start: u16,
    /// Active span before downstream scaling.
    pub crop: u16,
}
impl Axis {
    const fn native(extent: u16) -> Self {
        Self {
            extent,
            sensor_crop: 0,
            sensor_binning: 1000,
            bns_binning: 1000,
            crop_start: 0,
            crop: extent,
        }
    }
}

/// Sensor geometry associated with this frame. Both crop stages must
/// refer to the same origin and belong to the active sensor array.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sensor {
    /// Horizontal sampling and crop.
    pub x: Axis,
    /// Vertical sampling and crop.
    pub y: Axis,
    /// Biquad shift adder before normalization (0 through 11).
    pub shift: u8,
}
impl Sensor {
    /// No binning, no crop and a zero scale-shift adder.
    #[must_use]
    pub const fn native(size: Size) -> Self {
        Self {
            x: Axis::native(size.width() as u16),
            y: Axis::native(size.height() as u16),
            shift: 0,
        }
    }

    /// Compute representable sensor-relative coordinates for one frame.
    pub fn radial(self, block: Block, size: Size) -> Result<Radial> {
        let div = match self.shift {
            0..=7 => 0,
            8..=9 => 1,
            10..=11 => 2,
            _ => return Err(Invalid::Scale.into()),
        };
        let x = project(self.x, size.width(), block, div)?;
        let y = project(self.y, size.height(), block, div)?;
        Ok(Radial {
            extent: [self.x.extent, self.y.extent],
            origin: [x.origin, y.origin],
            steps: [x.step, y.step],
            bins: [x.bin, y.bin],
            center: [x.center, y.center],
            shift: self.shift - 2 * div,
        })
    }
}

/// Checked frame-dependent parameters. Coordinate pairs are X then Y.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Radial {
    /// Full photosite dimensions.
    pub extent: [u16; 2],
    /// Crop position in photosites.
    pub origin: [u16; 2],
    /// Q8 sensor step used by sharpening.
    pub steps: [u16; 2],
    /// Q10 sampling rate after biquad normalization.
    pub bins: [u16; 2],
    /// Signed displacement from the even-aligned optical center.
    pub center: [i16; 2],
    /// Normalized hardware shift.
    pub shift: u8,
}

struct Coordinate {
    origin: u16,
    step: u16,
    bin: u16,
    center: i16,
}

fn project(axis: Axis, resolution: u32, block: Block, shift: u8) -> Result<Coordinate> {
    let extent = u64::from(axis.extent);
    let sensor = u64::from(axis.sensor_binning);
    let bns = u64::from(axis.bns_binning);
    let crop = u64::from(axis.crop);
    if extent == 0 || extent >= 32768 || sensor == 0 || bns == 0 || crop == 0 {
        return Err(Invalid::Geometry.into());
    }
    let offset = |x: u64| (u64::from(axis.sensor_crop) + bns * x / 1000) * sensor / 1000;
    let origin = offset(u64::from(axis.crop_start));
    let end = offset(u64::from(axis.crop_start) + crop);
    if end > extent || origin >= end {
        return Err(Invalid::Geometry.into());
    }
    let raw = sensor * bns * 1024;
    let step = if block == Block::Rgbp {
        raw / 1_000_000
    } else {
        raw * crop / u64::from(resolution) / 1_000_000
    };
    let center = origin as i32 - ((extent as i32 / 2) & !1);
    let bin = if shift == 0 {
        step
    } else {
        (step + (1 << (shift - 1))) >> shift
    };
    let center = round(center, shift);
    if !(1..16384).contains(&bin)
        || (block != Block::Mcfp && !(-16384..16384).contains(&center))
        || step / 4 > u64::from(u16::MAX)
        || (block == Block::Yuvp && (origin >= 16384 || !(1..4096).contains(&(step / 4))))
    {
        return Err(Invalid::Scale.into());
    }
    Ok(Coordinate {
        origin: origin as u16,
        bin: bin as u16,
        step: (step / 4) as u16,
        center: center as i16,
    })
}

// Match shift_right_round for positive and negative half steps.
pub(crate) const fn round(value: i32, shift: u8) -> i32 {
    if shift == 0 {
        return value;
    }
    (value + (1 << (shift - 1)) - (value < 0) as i32) >> shift
}

const fn pair([x, y]: [u16; 2]) -> u32 {
    x as u32 | ((y as u32) << 16)
}
impl Radial {
    pub(crate) fn emit(self, out: &mut impl Sink, block: Block) -> q::Result<()> {
        let xy = pair(self.center.map(i16::cast_unsigned));
        let rate = u32::from(self.bins[0]) | (u32::from(self.bins[1]) << 14);
        let shift = u32::from(self.shift);
        match block {
            Block::Rgbp => {
                out.write(r::BIN, pair(self.bins))?;
                out.write(r::SHIFT, shift)?;
                out.write(r::CENTER, xy & 0x7fff_7fff)
            }
            Block::Mcfp => {
                out.write(m::BIN, rate)?;
                out.write(m::SHIFT, shift)?;
                out.write(m::CENTER, xy)
            }
            Block::Yuvp => {
                out.write(y::BIN, rate | (shift << 28))?;
                out.write(y::CENTER, xy & 0x7fff_7fff)?;
                out.consecutive(
                    y::SHARPEN_SENSOR,
                    &[pair(self.extent), pair(self.origin), pair(self.steps), 0],
                )
            }
        }
    }
}
