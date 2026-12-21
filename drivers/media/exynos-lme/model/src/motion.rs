//! Scalar reference for local motion. Model coordinates are integer
//! pixel offsets in the first input relative to the second. Ties prefer
//! the history vector and then the smallest displacement. This is a
//! behavioral search model, independent of the proprietary search order.
use crate::{Model, Result, surface::Frame};
use hw::Segment;
use sim::Bus;

struct Raster {
    pixels: Vec<u8>,
    census: Vec<u8>,
    pitch: u32,
    width: u32,
    height: u32,
}
impl Raster {
    fn load(bus: &Bus, segment: Segment, desc: &Frame) -> Self {
        let mut pixels = vec![0; segment.len as usize];
        bus.read(segment.addr, &mut pixels);
        let mut frame = Self {
            pixels,
            census: vec![0; segment.len as usize],
            pitch: desc.pitch,
            width: desc.width,
            height: desc.height,
        };
        if desc.weights[0] > 0 {
            for y in 0..frame.height {
                for x in 0..frame.width {
                    let at = frame.index(x, y);
                    let center = frame.pixels[at];
                    let mut mask = 0;
                    for [dx, dy] in [
                        [-1, -1],
                        [0, -1],
                        [1, -1],
                        [-1, 0],
                        [1, 0],
                        [-1, 1],
                        [0, 1],
                        [1, 1],
                    ] {
                        let p = frame.shift(x, y, [dx, dy]);
                        mask = (mask << 1) | u8::from(frame.pixels[p] < center);
                    }
                    frame.census[at] = mask;
                }
            }
        }
        frame
    }
    fn index(&self, x: u32, y: u32) -> usize {
        (y * self.pitch + x) as usize
    }
    fn shift(&self, x: u32, y: u32, [dx, dy]: [i32; 2]) -> usize {
        self.index(
            x.saturating_add_signed(dx).min(self.width - 1),
            y.saturating_add_signed(dy).min(self.height - 1),
        )
    }
}
struct Search<'a> {
    desc: &'a Frame,
    reference: Raster,
    current: Raster,
}
#[derive(Clone, Copy)]
struct Match {
    shift: [i32; 2],
    residual: u16,
}
impl Search<'_> {
    fn score(&self, left: u32, top: u32, shift: [i32; 2]) -> (u32, u16) {
        let mut delta = [0; 32];
        let mut n = 0;
        let mut ad = 0;
        let mut sad = 0;
        let mut ct = 0;
        for y in top..(top + 4).min(self.desc.height) {
            for x in left..(left + 8).min(self.desc.width) {
                let old = self.reference.shift(x, y, shift);
                let new = self.current.index(x, y);
                let d = i32::from(self.reference.pixels[old]) - i32::from(self.current.pixels[new]);
                delta[n] = d;
                n += 1;
                ad += d
                    .unsigned_abs()
                    .saturating_sub(self.desc.noise.cast_unsigned());
                sad += d.unsigned_abs();
                ct += (self.reference.census[old] ^ self.current.census[new]).count_ones();
            }
        }
        let mean = delta[..n].iter().sum::<i32>() / (n as u32).cast_signed();
        let zsad = delta[..n].iter().map(|v| v.abs_diff(mean)).sum::<u32>();
        let [wc, wa, ws, wz] = self.desc.weights;
        (ct * wc + ad * wa + sad * ws + zsad * wz, sad as u16)
    }
    fn best(&self, left: u32, top: u32, seed: [i32; 2]) -> Match {
        let [rx, ry] = self.desc.radius;
        let mut best = (u32::MAX, u32::MAX, u32::MAX);
        let mut found = Match {
            shift: [0; 2],
            residual: 0,
        };
        for dy in -ry..=ry {
            for dx in -rx..=rx {
                let shift = [dx, dy];
                let (cost, residual) = self.score(left, top, shift);
                let rank = (
                    cost,
                    dx.abs_diff(seed[0]) + dy.abs_diff(seed[1]),
                    dx.unsigned_abs() + dy.unsigned_abs(),
                );
                if rank < best {
                    best = rank;
                    found = Match { shift, residual };
                }
            }
        }
        found
    }
}
fn point(segment: Segment, index: u32, bytes: u32) -> hw::BusAddr {
    segment.addr.offset(u64::from(index * bytes))
}
impl Model {
    pub(super) fn process(&mut self, bus: &mut Bus) -> Result<()> {
        let frame = self.decode()?;
        if frame.first {
            self.rotation = 0;
        }
        let read = frame.history[self.rotation];
        let write = frame.history[self.rotation ^ 1];
        let search = Search {
            desc: &frame,
            reference: Raster::load(bus, frame.inputs[0], &frame),
            current: Raster::load(bus, frame.inputs[1], &frame),
        };
        let cells = frame.width.div_ceil(16);
        let rows = frame.height.div_ceil(16);
        let mut history = vec![[0i32; 3]; (cells * rows) as usize];
        for row in 0..frame.height.div_ceil(4) {
            for col in 0..frame.width.div_ceil(8) {
                let cell = (row / 4) * cells + col / 2;
                let mut bytes = [0; 2];
                if !frame.first && !frame.forward {
                    let y = if self.rotation == 0 {
                        rows - 1 - row / 4
                    } else {
                        row / 4
                    };
                    bus.read(point(read, y * cells + col / 2, 2), &mut bytes);
                }
                let seed = bytes.map(|v| i32::from(v.cast_signed()));
                let result = search.best(8 * col, 4 * row, seed);
                let index = row * frame.width.div_ceil(8) + col;
                let [dx, dy] = result.shift;
                let word = (dx.cast_unsigned() & 65535) | (dy.cast_unsigned() << 16);
                bus.write_u32_le(point(frame.vectors, index, 4), word);
                if let Some(sad) = frame.sad {
                    bus.write(point(sad, index, 2), &result.residual.to_le_bytes());
                }
                let sum = &mut history[cell as usize];
                sum[0] += dx;
                sum[1] += dy;
                sum[2] += 1;
            }
        }
        for (i, [dx, dy, n]) in history.into_iter().enumerate() {
            let cursor = i as u32;
            let dest = if self.rotation == 0 {
                cursor
            } else {
                (rows - 1 - cursor / cells) * cells + cursor % cells
            };
            let data = [dx, dy].map(|v| ((v / n) as i8).cast_unsigned());
            bus.write(point(write, dest, 2), &data);
        }
        self.rotation ^= 1;
        Ok(())
    }
}
