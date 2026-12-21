//! Lens shading grid coordinates.
//!
//! linux: `is_hw_rgbp_s_size_regs` and `rgbp_hw_s_grid_cfg`.
//! Unlike the denoiser the shading stage uses the upstream Bayer
//! crop offset and Q10 binning rounded before computing the crop.

use crate::{Axis, Invalid, Result, Sensor, Size, regs::rgbp as r};
use pablo_cmdq::{self as q, Sink};

/// Lens-shading geometry from the same calibration set as the shading
/// gains and correction tables. Supplying it enables the shading block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shading {
    /// Horizontal and vertical steps from calibration, 20 bits each.
    pub step: [u32; 2],
    /// Start of the active crop in the upstream Bayer raster.
    pub bayer_crop: [u16; 2],
    /// Calibrated sensor center. Omit for the midpoint of the native array.
    pub center: Option<[u16; 2]>,
}

/// Projected shading origin, including the independently scaled radial offset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Grid {
    /// Effective Q10 binning.
    pub bins: [u16; 2],
    /// Calibration steps.
    pub step: [u32; 2],
    /// Grid crop in step units.
    pub crop: [u32; 2],
    /// Signed distance of the start photosite from the calibrated center.
    pub radial: [i16; 2],
}

impl Shading {
    /// Validate the upstream crop and compute hardware grid fields.
    pub fn grid(self, sensor: Sensor, source: Size) -> Result<Grid> {
        let mut grid = Grid {
            bins: [0; 2],
            step: self.step,
            crop: [0; 2],
            radial: [0; 2],
        };
        for (i, axis) in [sensor.x, sensor.y].into_iter().enumerate() {
            let center = self.center.map_or(axis.extent / 2, |c| c[i]);
            let (bin, crop, delta) = project(
                axis,
                source.dimensions()[i],
                center,
                self.bayer_crop[i],
                self.step[i],
            )?;
            grid.bins[i] = bin;
            grid.crop[i] = crop;
            grid.radial[i] = delta;
        }
        Ok(grid)
    }
}
fn project(axis: Axis, span: u32, center: u16, bayer: u16, step: u32) -> Result<(u16, u32, i16)> {
    if axis.extent >= 32768 || center >= axis.extent {
        return Err(Invalid::Geometry.into());
    }
    let sensor = u64::from(axis.sensor_binning);
    let bins = sensor * u64::from(axis.bns_binning) * 1024 / 1_000_000;
    if !(1..16384).contains(&bins) || !(1..1 << 20).contains(&step) {
        return Err(Invalid::Scale.into());
    }
    let photosite = |x: u64| x * bins / 1024 + u64::from(axis.sensor_crop) * sensor / 1000;
    let start = photosite(u64::from(bayer));
    let end = photosite(u64::from(bayer) + u64::from(span));
    if end <= start || end > u64::from(axis.extent) {
        return Err(Invalid::Geometry.into());
    }
    let crop = start * u64::from(step);
    let delta = start as i32 - i32::from(center);
    if crop >= 1 << 25 || !(-16384..16384).contains(&delta) {
        return Err(Invalid::Scale.into());
    }
    Ok((bins as u16, crop as u32, delta as i16))
}
impl Grid {
    pub(crate) fn emit(self, out: &mut impl Sink) -> q::Result<()> {
        let pair = |[x, y]: [u16; 2]| u32::from(x) | (u32::from(y) << 16);
        out.consecutive(
            r::SHADING_GRID,
            &[pair(self.bins), self.step[0], self.step[1]],
        )?;
        let center = pair(self.radial.map(i16::cast_unsigned)) & 0x7fff_7fff;
        out.consecutive(r::SHADING_ORIGIN, &[self.crop[0], self.crop[1], center])?;
        out.write(r::SHADING_BYPASS, 0)
    }
}
