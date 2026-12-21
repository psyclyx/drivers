//! Separable reference filter. Read signed Q9 taps from the live
//! register file. Columns and rows clamp independently at crop edges.
use crate::{Error, Result};
use blit_model::Sample;
use exynos_mcsc::regs as r;
use hw::Reg;
use pablo_cmdq_model::Registers;
use std::vec::Vec;

pub(super) struct Image {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<Sample>,
}
impl Image {
    pub(super) fn new(width: u32, height: u32, samples: &[Sample], limit: usize) -> Result<Self> {
        if width == 0
            || height == 0
            || width > 8192
            || height > 65535
            || samples.len() != (width * height) as usize
        {
            return Err(Error::Stream);
        }
        if samples.len() > limit {
            return Err(Error::Overflow);
        }
        Ok(Self {
            width,
            height,
            pixels: samples.to_vec(),
        })
    }
    pub(super) fn produce(
        width: u32,
        height: u32,
        limit: usize,
        mut render: impl FnMut(u32, u32) -> Sample,
    ) -> Result<Self> {
        let len = width.checked_mul(height).ok_or(Error::Overflow)? as usize;
        if len > limit {
            return Err(Error::Overflow);
        }
        let mut pixels = Vec::new();
        pixels.try_reserve_exact(len).map_err(|_| Error::Overflow)?;
        for row in 0..height {
            for col in 0..width {
                pixels.push(render(col, row));
            }
        }
        Ok(Self {
            width,
            height,
            pixels,
        })
    }
    pub(super) fn generate(width: u32, height: u32, limit: usize, seed: u8) -> Result<Self> {
        Self::produce(width, height, limit, |x, y| {
            Sample::from_bytes([seed.wrapping_add((y * width + x) as u8), 128, 128, 255])
        })
    }
    pub(super) fn get(&self, x: u32, y: u32) -> Sample {
        self.pixels[(y * self.width + x) as usize]
    }
    pub(super) fn filter(
        &self,
        regs: &Registers,
        port: usize,
        post: bool,
        limit: usize,
    ) -> Result<Self> {
        let ([left, top], base, banks) = if post {
            (
                [0, 0],
                r::POST_SRC,
                [r::POST_Y_H, r::POST_C_H, r::POST_Y_V, r::POST_C_V],
            )
        } else {
            (
                unpack(regs.read(r::POLY_POS.at(port, 0x100))),
                r::POLY_SRC,
                [r::POLY_Y_H, r::POLY_C_H, r::POLY_Y_V, r::POLY_C_V],
            )
        };
        let field = |word| regs.read(base.at(port, 0x100).at(word, 4));
        let [width, height] = unpack(field(0));
        let [columns, rows] = unpack(field(1));
        if [width, height, columns, rows].contains(&0)
            || (width | columns | left) & 1 != 0
            || left + width > self.width
            || top + height > self.height
            || (post && [width, height] != [self.width, self.height])
            || field(6) != 1
        {
            return Err(Error::Geometry);
        }
        let [yh, ch, yv, cv] = banks.map(|w| w.at(port, 0x100));
        let x = Axis::new(width, columns, field(2), field(4))?;
        let y = Axis::new(height, rows, field(3), field(5))?;
        let luma = Weights::<8>::new(regs, yh, 16)?;
        let chroma = Weights::<4>::new(regs, ch, 16)?;
        let mid = Self::produce(columns, height, limit, |col, row| {
            let read = |pos| self.get(left + pos, top + row);
            let one =
                |component| chroma.apply(x, col / 2, width / 2, |pos| read(pos * 2).0[component]);
            Sample([
                luma.apply(x, col, width, |pos| read(pos).0[0]),
                one(1),
                one(2),
                65535,
            ])
        })?;
        let luma = Weights::<4>::new(regs, yv, 8)?;
        let chroma = Weights::<4>::new(regs, cv, 8)?;
        Self::produce(columns, rows, limit, |col, row| {
            let one = |filter: &Weights<4>, component| {
                filter.apply(y, row, height, |pos| mid.get(col, pos).0[component])
            };
            Sample([one(&luma, 0), one(&chroma, 1), one(&chroma, 2), 65535])
        })
    }
}
fn unpack(value: u32) -> [u32; 2] {
    [value >> 16, value & 65535]
}

#[derive(Clone, Copy)]
struct Axis {
    step: u32,
    offset: u32,
}
impl Axis {
    fn new(source: u32, target: u32, step: u32, offset: u32) -> Result<Self> {
        if step == 0
            || step >= 1 << 28
            || offset >= 1 << 20
            || u64::from(step) != (u64::from(source) << 20) / u64::from(target)
        {
            return Err(Error::Geometry);
        }
        Ok(Self { step, offset })
    }
}
struct Weights<const N: usize>([[i32; N]; 9]);
impl<const N: usize> Weights<N> {
    fn new(regs: &Registers, base: Reg<u32>, stride: usize) -> Result<Self> {
        let mut set = [[0; N]; 9];
        for (index, taps) in set.iter_mut().enumerate() {
            for (tap, value) in taps.iter_mut().enumerate() {
                let pair = regs.read(base.at(index, stride).at(tap / 2, 4));
                let raw = pair >> ((tap % 2) * 16);
                *value = (raw << 21).cast_signed() >> 21;
            }
            if taps.iter().sum::<i32>() != 512 {
                return Err(Error::Geometry);
            }
        }
        Ok(Self(set))
    }
    fn apply(&self, axis: Axis, dest: u32, length: u32, sample: impl Fn(u32) -> u16) -> u16 {
        let point = u64::from(axis.step) * u64::from(dest) + u64::from(axis.offset);
        let phase = ((point >> 16) & 15) as usize;
        let taps = &self.0[phase.min(16 - phase)];
        let first = ((point >> 20) as i32) + 1 - (N as u32 / 2).cast_signed();
        let mut sum = 256;
        for (i, &gain) in taps.iter().enumerate() {
            if gain != 0 {
                let k = if phase <= 8 { i } else { N - i - 1 };
                let position =
                    (first + (k as u32).cast_signed()).clamp(0, length.cast_signed() - 1);
                sum += gain * i32::from(sample(position.cast_unsigned()));
            }
        }
        (sum >> 9).clamp(0, 65535).cast_unsigned() as u16
    }
}
