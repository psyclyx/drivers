//! Reference sampler and alpha transfer for uncompressed SDR lists.
use crate::{Decoded, decode::Registers, image::View};
use blit::Rect;
use blit_model::{Mappings, Raster, Sample};
use exynos_color::{HORIZONTAL, VERTICAL};
use exynos_g2d::Family;
use sim::Bus;

fn taps<const N: usize>(
    regs: &Registers,
    base: u32,
    reset: &[[i16; 9]; N],
) -> Decoded<[[i16; 9]; N]> {
    if regs.required(base).is_err() {
        return Ok(*reset);
    }
    let mut table = [[0i16; 9]; N];
    for (i, tap) in table.iter_mut().flatten().enumerate() {
        let bits = regs.required(base + (i as u32) * 4)?;
        *tap = ((bits << 21).cast_signed() >> 21) as i16;
    }
    for phase in 0..9 {
        if table.iter().map(|t| t[phase]).sum::<i16>() != 512 {
            return Err("non-unity phase");
        }
    }
    Ok(table)
}

struct Kernel {
    x: [[i16; 9]; 8],
    y: [[i16; 9]; 4],
}
fn phase<const N: usize>(table: &[[i16; 9]; N], step: u32) -> [i64; N] {
    let index = ((step >> 12) & 15) as usize;
    core::array::from_fn(|i| {
        i64::from(if index <= 8 {
            table[i][index]
        } else {
            table[N - i - 1][16 - index]
        })
    })
}
fn coordinate(fixed: u32, tap: usize, center: i32, start: i32, end: i32, sub: u32) -> u32 {
    let index = (fixed >> 16).cast_signed() + (tap as u32).cast_signed() - center;
    (start + index * sub.cast_signed())
        .clamp(start, end - 1)
        .cast_unsigned()
}
impl Kernel {
    fn read(regs: &Registers, base: u32) -> Decoded<Self> {
        Ok(Self {
            y: taps(regs, base, &VERTICAL[0])?,
            x: taps(regs, base + 0x90, &HORIZONTAL[0])?,
        })
    }
    fn sample(
        &self,
        bus: &Bus,
        raster: &Raster,
        crop: Rect,
        xy: [u32; 2],
        sub: (u32, u32),
    ) -> Decoded<Sample> {
        let fx = xy[0] / sub.0;
        let fy = xy[1] / sub.1;
        let horizontal = phase(&self.x, fx);
        let vertical = phase(&self.y, fy);
        let mut sum = [0i64; 4];
        for (j, cy) in vertical.into_iter().enumerate() {
            if cy == 0 {
                continue;
            }
            let y = coordinate(fy, j, 1, crop.y1, crop.y2, sub.1);
            for (i, cx) in horizontal.into_iter().enumerate() {
                if cx == 0 {
                    continue;
                }
                let x = coordinate(fx, i, 3, crop.x1, crop.x2, sub.0);
                let sample = raster.read(bus, x, y).map_err(|_| "filter read")?;
                for (acc, value) in sum.iter_mut().zip(sample.0) {
                    *acc += i64::from(value) * cx * cy;
                }
            }
        }
        Ok(Sample(sum.map(|v| {
            ((v + (1 << 17)) >> 18).clamp(0, 65535).cast_unsigned() as u16
        })))
    }
}
struct Scaler {
    step: [u32; 2],
    origin: [u32; 2],
    main: Kernel,
    chroma: Kernel,
}
impl Scaler {
    fn read(regs: &Registers, base: u32, crop: Rect, size: (u32, u32)) -> Decoded<Option<Self>> {
        let mode = regs.required(base + 0x48)?;
        let step = [regs.required(base + 0x4c)?, regs.required(base + 0x50)?];
        let origin = [regs.required(base + 0x54)?, regs.required(base + 0x58)?];
        if step
            != [
                (crop.width() << 16) / size.0,
                (crop.height() << 16) / size.1,
            ]
            || step.iter().any(|v| !(8192..=262_144).contains(v))
        {
            return Err("inconsistent coordinate step");
        }
        if mode == 0 {
            if origin != [0; 2] || step != [65536; 2] {
                return Err("disabled scaler");
            }
            return Ok(None);
        }
        if mode & 3 != 3 {
            return Err("incorrect scaler mode");
        }
        let filter = 0x6000 + (mode >> 4) * 0x400;
        Ok(Some(Self {
            step,
            origin,
            main: Kernel::read(regs, filter)?,
            chroma: Kernel::read(regs, filter + 0x200)?,
        }))
    }
    fn sample(&self, bus: &Bus, raster: &Raster, crop: Rect, x: u32, y: u32) -> Decoded<Sample> {
        let xy = [
            x * self.step[0] + self.origin[0],
            y * self.step[1] + self.origin[1],
        ];
        let mut value = self.main.sample(bus, raster, crop, xy, (1, 1))?;
        let sub = raster.format().sampling();
        if sub != (1, 1) {
            let chroma = self.chroma.sample(bus, raster, crop, xy, sub)?;
            value.0[1..3].copy_from_slice(&chroma.0[1..3]);
        }
        Ok(value)
    }
}

pub(super) struct Layer {
    pub(super) window: Rect,
    pub(super) image: Option<View>,
    color: Sample,
    rotation: u32,
    scale: Option<Scaler>,
    blend: u32,
    command: u32,
    alpha: u8,
}
impl Layer {
    pub(super) fn read(
        regs: &Registers,
        base: u32,
        maps: &Mappings,
        family: Family,
    ) -> Decoded<Self> {
        let window = regs.rect(base + 0xc)?;
        let command = regs.required(base)?;
        if command & 1 == 0 {
            return Err("inactive source");
        }
        let image = if regs.required(base + 4)? == 0 {
            Some(View::read(regs, base, maps, family)?)
        } else {
            None
        };
        let [mut alpha, r, g, b] = regs.required(base + 0x5c)?.to_be_bytes();
        if regs.required(base + 0x28)? & 0xf000 == 0x5000 {
            alpha = 255;
        }
        let color = Sample::from_bytes([r, g, b, alpha]);
        let rotation = regs.required(base + 8)?;
        let size = if rotation & 1 != 0 {
            (window.height(), window.width())
        } else {
            (window.width(), window.height())
        };
        let scale = Scaler::read(regs, base, regs.rect(base + 0x2c)?, size)?;
        let blend = regs.required(base + 0x3c)?;
        if !matches!(blend, 0x106 | 0x4_2222 | 0x4_2206) {
            return Err("unknown blend factors");
        }
        let channels = regs.required(base + 0x60)?;
        let alpha = channels as u8;
        if u32::from(alpha) * 0x0101_0101 != channels {
            return Err("nonuniform global alpha");
        }
        Ok(Self {
            window,
            image,
            color,
            rotation,
            scale,
            blend,
            command,
            alpha,
        })
    }
    fn sample(&self, bus: &Bus, x: u32, y: u32) -> Decoded<Option<Sample>> {
        let w = self.window;
        if x < w.x1.cast_unsigned()
            || x >= w.x2.cast_unsigned()
            || y < w.y1.cast_unsigned()
            || y >= w.y2.cast_unsigned()
        {
            return Ok(None);
        }
        let Some(image) = self.image.as_ref() else {
            return Ok(Some(self.color));
        };
        let raster = image.raster.as_ref().ok_or("missing input raster")?;
        let clip = image.span.clip;
        let mut col = x - w.x1.cast_unsigned();
        let mut row = y - w.y1.cast_unsigned();
        if self.rotation & 16 != 0 {
            col = w.width() - 1 - col;
        }
        if self.rotation & 32 != 0 {
            row = w.height() - 1 - row;
        }
        if self.rotation & 1 != 0 {
            (col, row) = (w.height() - 1 - row, col);
        }
        let value = if let Some(scale) = &self.scale {
            scale.sample(bus, raster, clip, col, row)?
        } else {
            raster
                .read(
                    bus,
                    clip.x1.cast_unsigned() + col,
                    clip.y1.cast_unsigned() + row,
                )
                .map_err(|_| "input raster read")?
        };
        Ok(Some(image.matrix.map_or(value, |m| m.apply(value))))
    }
    fn blend(&self, source: Sample, destination: Sample) -> Sample {
        let sa = u64::from(source.0[3]);
        let ga = u64::from(self.alpha) * 257;
        let opacity = mul(sa, ga);
        let replace = self.command & 2 != 0 || self.blend == 0x106;
        let mut result = Sample::default();
        for i in 0..4 {
            let mut fg = u64::from(source.0[i]);
            if !replace && i < 3 && self.blend == 0x4_2222 {
                fg = mul(fg, sa);
            }
            let dest = if replace {
                0
            } else {
                mul(u64::from(destination.0[i]), 65535 - opacity)
            };
            result.0[i] = (mul(fg, ga) + dest).min(65535) as u16;
        }
        result
    }
}
const fn mul(a: u64, b: u64) -> u64 {
    (a * b + 32767) / 65535
}

pub(super) fn render(
    bus: &mut Bus,
    output: &View,
    layers: &[Layer],
    limit: u32,
    hdr: bool,
) -> Decoded<bool> {
    let Some(target) = &output.raster else {
        return Ok(false);
    };
    if hdr
        || layers
            .iter()
            .any(|l| l.image.as_ref().is_some_and(|v| v.raster.is_none()))
    {
        return Ok(false);
    }
    let r = output.span.clip;
    if r.width() * r.height() > limit {
        return Ok(false);
    }
    for y in r.y1.cast_unsigned()..r.y2.cast_unsigned() {
        for x in r.x1.cast_unsigned()..r.x2.cast_unsigned() {
            let mut value = Sample::default();
            for layer in layers {
                if let Some(src) = layer.sample(bus, x, y)? {
                    value = layer.blend(src, value);
                }
            }
            let out = output.matrix.map_or(value, |m| m.apply(value));
            target
                .write(bus, x, y, out)
                .map_err(|_| "output raster write")?;
        }
    }
    Ok(true)
}
