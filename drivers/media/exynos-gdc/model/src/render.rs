//! Bilinear grid and sample interpolation in Q13. Compression remains
//! opaque, with a byte-exact bypass for matching SBWC layouts.
use crate::{
    Error, Processor, Result,
    surface::{Decoder, Surface},
};
use blit_model::{Raster, Sample};
use exynos_gdc::{EDGE, regs as r};
use hw::{Reg, Segment};
use pablo_cmdq_model::{Registers, Shot};
use sim::{Bus, Ctx};

const Q: u32 = 8192;
fn unpack(x: u32) -> [u32; 2] {
    [x & 0xffff, x >> 16]
}

struct Geometry {
    input: [u32; 2],
    output: [u32; 2],
    start: [u32; 2],
    factor: [u32; 2],
    shift: [u32; 2],
    step: [u32; 2],
    bypass: bool,
    output_grid: bool,
}
impl Geometry {
    fn new(regs: &Registers) -> Result<Self> {
        let input = unpack(regs.read(r::INPUT_ORG_SIZE));
        let output = unpack(regs.read(r::OUT_CROP_SIZE));
        let crop = unpack(regs.read(r::INPUT_CROP_SIZE));
        let origin = unpack(regs.read(r::INPUT_CROP_START));
        let offset = unpack(regs.read(r::OUT_CROP_START));
        let step = unpack(regs.read(r::OUT_SCALE));
        let factor = unpack(regs.read(r::SCALE));
        let shifts = regs.read(r::SCALE_SHIFTER);
        let shift = [shifts & 7, (shifts >> 4) & 7];
        let bypass = regs.read(r::YUV_FORMAT) & 64 != 0;
        let output_grid = regs.read(r::GRID_MODE) == 1;
        let mut start = [0; 2];
        for i in 0..2 {
            let range = if i == 0 { 96..=16384 } else { 64..=12288 };
            if !range.contains(&input[i])
                || !range.contains(&output[i])
                || crop[i] == 0
                || origin[i] + crop[i] > input[i]
                || offset[i] >= crop[i]
                || factor[i] == 0
                || !(4096..=8192).contains(&step[i])
                || offset[i] * Q + step[i] * output[i] > crop[i] * Q
            {
                return Err(Error::Geometry);
            }
            start[i] = (origin[i] + offset[i]) * Q;
        }
        if bypass && (input != output || input != crop) {
            return Err(Error::Geometry);
        }
        Ok(Self {
            input,
            output,
            start,
            factor,
            shift,
            step,
            bypass,
            output_grid,
        })
    }
    fn source(&self, regs: &Registers, displacement_fraction: u8, x: u32, y: u32) -> [u32; 2] {
        if self.bypass {
            return [x * Q, y * Q];
        }
        let point = [x, y];
        let mut source = [0; 2];
        let mut cell = [0; 2];
        for i in 0..2 {
            source[i] = self.start[i] + point[i] * self.step[i];
            let reference = if self.output_grid {
                point[i] * Q
            } else {
                source[i]
            };
            let normalized =
                (u64::from(reference) * u64::from(self.factor[i])) >> (8 + self.shift[i]);
            cell[i] = (normalized * 32 / [16384, 12288][i]).min(u64::from(32 * Q - 1)) as u32;
        }
        for (i, grid) in [r::GRID_DX, r::GRID_DY].into_iter().enumerate() {
            let delta =
                displacement(regs, grid, cell) * i64::from(Q) / (1i64 << displacement_fraction);
            let end = (self.input[i] - 1) * Q;
            source[i] = (i64::from(source[i]) + delta)
                .clamp(0, i64::from(end))
                .cast_unsigned() as u32;
        }
        source
    }
}

fn bilinear([tl, tr, bl, br]: [i64; 4], x: u32, y: u32) -> i64 {
    let one = i64::from(Q);
    let dx = i64::from(x % Q);
    let dy = i64::from(y % Q);
    let top = tl * (one - dx) + tr * dx;
    let bottom = bl * (one - dx) + br * dx;
    (top * (one - dy) + bottom * dy + one * one / 2).div_euclid(one * one)
}
fn displacement(regs: &Registers, grid: Reg<u32>, [x, y]: [u32; 2]) -> i64 {
    let index = (y / Q) as usize * EDGE + (x / Q) as usize;
    let values = [0, 1, EDGE, EDGE + 1].map(|n| {
        let word = regs.read(grid.at(index + n, 4));
        i64::from((word << 8).cast_signed() >> 8)
    });
    bilinear(values, x, y)
}
fn sample(bus: &Bus, src: Raster, [x, y]: [u32; 2], [width, height]: [u32; 2]) -> Result<Sample> {
    let left = x / Q;
    let top = y / Q;
    let tl = src.read(bus, left, top)?;
    if x.is_multiple_of(Q) && y.is_multiple_of(Q) {
        return Ok(tl);
    }
    let right = (left + 1).min(width - 1);
    let bottom = (top + 1).min(height - 1);
    let values = [
        tl,
        src.read(bus, right, top)?,
        src.read(bus, left, bottom)?,
        src.read(bus, right, bottom)?,
    ];
    Ok(Sample(core::array::from_fn(|lane| {
        bilinear(values.map(|s| i64::from(s.0[lane])), x, y).cast_unsigned() as u16
    })))
}

fn disjoint(source: Surface, destination: Surface) -> Result<()> {
    let mut checked = [Segment::default(); 8];
    for (i, area) in source
        .planes()
        .into_iter()
        .chain(destination.planes())
        .enumerate()
    {
        if area.len == 0 {
            continue;
        }
        if checked[..i]
            .iter()
            .any(|other| other.len != 0 && other.addr.0 < area.end() && area.addr.0 < other.end())
        {
            return Err(Error::Address);
        }
        checked[i] = area;
    }
    Ok(())
}
fn copy(bus: &mut Bus, from: Segment, to: Segment) -> Result<()> {
    if from.len != to.len {
        return Err(Error::Address);
    }
    let mut bytes = [0u8; 1024];
    let mut offset = 0;
    while offset < from.len {
        let n = (from.len - offset).min(1024);
        bus.read(
            from.addr.offset(u64::from(offset)),
            &mut bytes[..n as usize],
        );
        bus.write(to.addr.offset(u64::from(offset)), &bytes[..n as usize]);
        offset += n;
    }
    Ok(())
}

impl Processor {
    pub(super) fn process(&mut self, cx: &mut Ctx, regs: &Registers, shot: Shot) -> Result<()> {
        if shot.index != 0 || self.cfg.displacement_fraction > 23 {
            return Err(Error::Format);
        }
        let geom = Geometry::new(regs)?;
        let decoder = Decoder {
            regs,
            maps: &self.maps,
            addr: self.cfg.queue.addressing,
        };
        let source = decoder.decode(false, geom.input)?;
        let dst = decoder.decode(true, geom.output)?;
        disjoint(source, dst)?;
        if let (
            Surface::Blocks {
                format: a,
                planes: from,
            },
            Surface::Blocks {
                format: b,
                planes: to,
            },
        ) = (source, dst)
            && geom.bypass
            && a == b
        {
            for (input, output) in from.segments.into_iter().zip(to.segments) {
                copy(cx, input, output)?;
            }
            return Ok(());
        }
        let Surface::Raw(src) = source else {
            return Err(Error::Codec);
        };
        let [width, height] = geom.output;
        let dest = match dst {
            Surface::Raw(raster) => Some(raster),
            Surface::Blocks { .. } => return Err(Error::Codec),
            Surface::Stream => {
                if (width * height) as usize > self.cfg.stream_limit {
                    return Err(Error::Overflow);
                }
                None
            }
        };
        if geom.bypass
            && let Some(target) = dest
            && target.format() == src.format()
            && src.planes().pitch == [width, 0, 0, 0]
            && target.planes().pitch == src.planes().pitch
        {
            return copy(cx, src.planes().segments[0], target.planes().segments[0]);
        }
        for y in 0..height {
            for x in 0..width {
                let point = geom.source(regs, self.cfg.displacement_fraction, x, y);
                let pixel = sample(cx, src, point, geom.input)?;
                if let Some(target) = dest {
                    target.write(cx, x, y, pixel)?;
                } else {
                    self.stream.push(pixel);
                }
            }
        }
        Ok(())
    }
}
