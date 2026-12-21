//! Decode DMA planes and CSC words directly from the fetched list.
use crate::{Decoded, decode::Registers};
use blit::{Planes, Rect};
use blit_model::{Format, Mappings, Raster, Sample};
use exynos_g2d::Family;

/// Addressed image and active region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    /// Hardware color mode.
    pub mode: u32,
    /// Stored width.
    pub width: u32,
    /// Stored height.
    pub height: u32,
    /// Active rectangle.
    pub clip: Rect,
    /// Plane DMA spans in G2D order.
    pub planes: Planes,
}

#[derive(Clone, Copy)]
pub(super) struct Matrix {
    coeff: [i16; 9],
    output: bool,
    full: bool,
}
impl Matrix {
    fn read(regs: &Registers, base: u32, output: bool) -> Decoded<Self> {
        let mode = regs.required(base + if output { 0x58 } else { 0x88 })?;
        let start = if output {
            0x2100
        } else {
            0x2000 + 36 * (mode & 3)
        };
        let mut coeff = [0; 9];
        for (i, c) in coeff.iter_mut().enumerate() {
            *c = (regs.required(start + i as u32 * 4)? as u16).cast_signed();
        }
        Ok(Self {
            coeff,
            output,
            full: mode & 16 != 0,
        })
    }
    pub(super) fn apply(self, pixel: Sample) -> Sample {
        let mut src = pixel.0.map(i64::from);
        let bias = [if self.full { 0 } else { 16 * 257 }, 128 * 257, 128 * 257];
        if !self.output {
            for i in 0..3 {
                src[i] -= bias[i];
            }
        }
        let mut dst = pixel;
        for (i, row) in self.coeff.as_chunks::<3>().0.iter().enumerate() {
            let sum = row
                .iter()
                .zip(src)
                .map(|(&c, s)| i64::from(c) * s)
                .sum::<i64>();
            let level = ((sum + 256) >> 9) + if self.output { bias[i] } else { 0 };
            dst.0[i] = level.clamp(0, 65535).cast_unsigned() as u16;
        }
        dst
    }
}

pub(super) struct View {
    pub(super) span: Span,
    pub(super) raster: Option<Raster>,
    pub(super) matrix: Option<Matrix>,
}
struct Shape {
    output: bool,
    base: u32,
    mode: u32,
    depth: u32,
    planar: bool,
    sampling: (u32, u32),
    width: u32,
    height: u32,
}
impl Shape {
    fn new(regs: &Registers, base: u32) -> Decoded<Self> {
        let output = base == 0x120;
        let mode = regs.required(base + if output { 0xc } else { 0x28 })?;
        let size = base + if output { 0x40 } else { 0x70 };
        let bias = u32::from(!output && mode & (1 << 20) != 0);
        let width = regs.required(size)? + bias;
        let height = regs.required(size + 4)? + bias;
        let index = (mode >> 16) & 15;
        let sampling = match index {
            8 | 9 => (2, 2),
            11 => (2, 1),
            0..=4 | 14 | 15 => (1, 1),
            _ => return Err("invalid format"),
        };
        let depth = if mode & (1 << 28) == 0 { 8 } else { 10 };
        if !width.is_multiple_of(sampling.0)
            || !height.is_multiple_of(sampling.1)
            || !(1..=8192).contains(&width)
            || !(1..=8192).contains(&height)
            || (depth == 10 && !matches!(index, 8 | 11))
            || mode & (1 << 29) != 0
        {
            return Err("invalid storage dimensions");
        }
        Ok(Self {
            output,
            base,
            mode,
            depth,
            planar: index == 9,
            sampling,
            width,
            height,
        })
    }
    fn raster(&self) -> Decoded<Format> {
        if self.sampling.0 != 1 {
            let reverse = self.mode & (1 << 24) == 0;
            if self.mode & 0xffff != 0x3210 || self.mode & (1 << 25) != 0 {
                return Err("invalid YCbCr order");
            }
            return Ok(if self.planar {
                Format::Planar { reverse }
            } else {
                Format::Semi {
                    horizontal: 2,
                    vertical: self.sampling.1 as u8,
                    reverse,
                    ten: self.depth == 10,
                }
            });
        }
        let lanes = match self.mode & 0xffff {
            0x3210 => [2, 1, 0, 3],
            0x3012 => [0, 1, 2, 3],
            0x5210 => [2, 1, 0, 4],
            0x5012 => [0, 1, 2, 4],
            _ => return Err("invalid component order"),
        };
        let bits = match (self.mode >> 16) & 15 {
            0 => [8; 4],
            1 => [5, 6, 5, 0],
            2 => [4; 4],
            3 => [8, 8, 8, 0],
            4 => [5, 5, 5, 1],
            14 => [10, 10, 10, 2],
            15 => [2, 10, 10, 10],
            _ => return Err("invalid RGB packing"),
        };
        Ok(Format::Packed { lanes, bits })
    }
    fn addr(&self, regs: &Registers, output: u32, input: u32) -> Decoded<u64> {
        regs.required(self.base + if self.output { output } else { input })
            .map(u64::from)
    }

    fn linear(
        &self,
        regs: &Registers,
        maps: &Mappings,
        stride: u32,
        tiled: bool,
    ) -> Decoded<(Planes, Option<Raster>)> {
        let mut addr = [0; 4];
        addr[0] = self.addr(regs, 0, 0x1c)?;
        if addr[0] & 3 != 0 {
            return Err("unaligned linear image");
        }
        let mut pitch = [stride, 0, 0, 0];
        if self.sampling.0 == 2 {
            if tiled || stride != 0 {
                return Err("invalid YUV stride");
            }
            addr[1] = self.addr(regs, 0x50, 0x80)?;
            pitch[0] = self.width * if self.depth == 10 { 2 } else { 1 };
            if self.planar {
                addr[2] = self.addr(regs, 0x54, 0x84)?;
                let chroma = regs.required(self.base + if self.output { 0x60 } else { 0xac })?;
                if chroma % 16 != 0 {
                    return Err("invalid planar stride");
                }
                pitch[1] = chroma;
                pitch[2] = chroma;
            } else {
                pitch[1] = pitch[0];
            }
        } else if tiled && (!self.output || !stride.is_multiple_of(16)) {
            return Err("invalid tiled surface");
        }
        let raster = Raster::bind(maps, self.raster()?, addr, pitch, self.width, self.height)
            .map_err(|_| "unmapped linear plane")?;
        if tiled {
            let planes = maps
                .planes(addr, pitch, [stride * self.height, 0, 0, 0])
                .map_err(|_| "unmapped tiled image")?;
            return Ok((planes, None));
        }
        Ok((raster.planes(), Some(raster)))
    }

    fn afbc(&self, regs: &Registers, maps: &Mappings) -> Decoded<Planes> {
        let start = self.addr(regs, 0x30, 0x64)?;
        let data = self.addr(regs, 0x34, 0x68)?;
        let wide = regs.get(self.base + if self.output { 0x94 } else { 0xb4 }) != 0;
        let (bw, bh) = if wide { (32, 8) } else { (16, 16) };
        if start & 127 != 0
            || self.output && (!self.width.is_multiple_of(bw) || !self.height.is_multiple_of(bh))
        {
            return Err("invalid AFBC alignment");
        }
        let blocks = self.width.div_ceil(bw) * self.height.div_ceil(bh);
        let head = blocks.div_ceil(8) * 128;
        if data != start + if self.output { u64::from(head) } else { 0 } {
            return Err("incorrect AFBC payload origin");
        }
        let bits = match (self.mode >> 16) & 15 {
            0 | 14 => 32,
            1 | 2 | 4 => 16,
            8 => {
                if self.depth == 10 {
                    16
                } else {
                    12
                }
            }
            11 => 2 * self.depth,
            _ => return Err("unsupported AFBC compression"),
        };
        let size = blocks * 32 * bits;
        let addresses = [start, start + u64::from(head), 0, 0];
        maps.planes(addresses, [0; 4], [head, size, 0, 0])
            .map_err(|_| "unmapped AFBC plane")
    }
    fn sbwc(&self, regs: &Registers, maps: &Mappings, family: Family) -> Decoded<Planes> {
        if self.planar
            || self.sampling.0 != 2
            || !self.width.is_multiple_of(32)
            || !self.height.is_multiple_of(4)
            || self.output && !self.height.is_multiple_of(self.sampling.1 * 4)
        {
            return Err("invalid SBWC dimensions");
        }
        let addr = [
            self.addr(regs, 0x34, 0x68)?,
            self.addr(regs, 0x30, 0x64)?,
            self.addr(regs, 0x54, 0x84)?,
            self.addr(regs, 0x50, 0x80)?,
        ];
        if addr[0] % 32 != 0 {
            return Err("unaligned SBWC luma");
        }
        let stride = self.base + if self.output { 0x70 } else { 0xa0 };
        let mode = regs.required(self.base + if self.output { 0x90 } else { 0xb0 })?;
        if mode != 0
            && (family == Family::Gs101
                || !matches!(mode, 0x21 | 0x31 | 0x41)
                || self.depth == 8 && mode == 0x41)
        {
            return Err("invalid SBWC rate");
        }
        let block = if mode == 0 {
            16 * self.depth
        } else {
            (mode & 0xf0) * 2
        };
        let payload = (self.width / 32) * block;
        let head = if mode == 0 {
            self.width.div_ceil(1024) * 16
        } else {
            0
        };
        let pitch = [payload, head, payload, head];
        for (i, &v) in pitch.iter().enumerate() {
            if regs.required(stride + 4 * ((i ^ 1) as u32))? != v {
                return Err("incorrect SBWC stride");
            }
        }
        let sub = self.sampling.1;
        let uv = self.height.div_ceil(4 * sub);
        let y = if mode == 0 { uv * sub } else { self.height / 4 };
        let pad = if mode == 0 && sub == 2 { 64 } else { 0 };
        let bytes = [
            y * payload + pad,
            y * head + 4 * pad,
            uv * payload + pad,
            uv * head + 2 * pad,
        ];
        for i in [0, 2] {
            if addr[i + 1] != addr[i] + if mode == 0 { u64::from(bytes[i]) } else { 0 } {
                return Err("incorrect SBWC header origin");
            }
        }
        maps.planes(addr, pitch, bytes)
            .map_err(|_| "unmapped SBWC plane")
    }
}

impl View {
    pub(super) fn read(
        regs: &Registers,
        base: u32,
        maps: &Mappings,
        family: Family,
    ) -> Decoded<Self> {
        let shape = Shape::new(regs, base)?;
        let Shape {
            width,
            height,
            mode,
            output,
            ..
        } = shape;
        let clip = regs.rect(base + if output { 0x10 } else { 0x2c })?;
        if clip.intersect(&Rect::from_size(width, height)) != Some(clip) {
            return Err("crop outside image");
        }
        let stride = regs.required(base + if output { 4 } else { 0x20 })?;
        let (planes, raster) = match (mode >> 20) & 7 {
            0 => shape.linear(regs, maps, stride, false)?,
            1 if stride == 0 => (shape.afbc(regs, maps)?, None),
            2 => shape.linear(regs, maps, stride, true)?,
            4 if stride == 0 => (shape.sbwc(regs, maps, family)?, None),
            _ => return Err("invalid compression combination"),
        };
        let matrix = if shape.sampling.0 == 2 {
            Some(Matrix::read(regs, base, output)?)
        } else {
            None
        };
        Ok(Self {
            span: Span {
                mode,
                width,
                height,
                clip,
                planes,
            },
            raster,
            matrix,
        })
    }
}
