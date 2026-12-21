//! Validate history routing and simulate temporal accumulation.
//!
//! The representative mixer uses little-endian signed displacement
//! pairs (whole-pixel model units) and counts frames per 2×2 cell.
//! Hardware matching precision and content-dependent weights depend
//! on tuning. The model exercises both read paths and the writes.
use crate::{Error, Input, Live, Result, Size, Transfer, decode::Decoder};
use blit_model::{Raster, Sample};
use exynos_be::regs::mcfp as r;
use pablo_cmdq::dma;
use sim::Bus;

struct Vectors {
    data: Vec<u8>,
    tile: Size,
}
impl Vectors {
    fn apply(&self, x: u32, y: u32, [width, height]: Size) -> [u32; 2] {
        if self.data.is_empty() {
            return [x, y];
        }
        let [w, h] = self.tile;
        let index = 4 * (width.div_ceil(w) * (y / h) + x / w) as usize;
        let offset = |i: usize| i32::from(i16::from_le_bytes([self.data[i], self.data[i + 1]]));
        [
            x.saturating_add_signed(offset(index)).min(width - 1),
            y.saturating_add_signed(offset(index + 2)).min(height - 1),
        ]
    }
}

struct Weights {
    nibble: bool,
    bytes: u32,
    data: Vec<u8>,
    destination: Option<Transfer>,
}
impl Weights {
    fn weight(&self, x: u32, y: u32) -> u8 {
        if self.data.is_empty() {
            return 1;
        }
        let row = y * self.bytes;
        let i = row + if self.nibble { x / 2 } else { x };
        let byte = self.data[i as usize];
        let weight = if self.nibble {
            (byte >> (4 * (x % 2))) & 15
        } else {
            byte
        };
        weight.max(1)
    }
    fn update(&self, bus: &mut Bus, width: u32) {
        let Some(plane) = self.destination else {
            return;
        };
        let mut row = vec![0; self.bytes as usize];
        for y in 0..plane.rows {
            row.fill(0);
            for x in 0..width / 2 {
                let next = self.weight(x, y).saturating_add(1);
                if self.nibble {
                    row[(x / 2) as usize] |= next.min(15) << (4 * (x % 2));
                } else {
                    row[x as usize] = next;
                }
            }
            bus.write(plane.row(y), &row);
        }
    }
}

fn mix(
    bus: &Bus,
    current: &mut [Sample],
    previous: Raster,
    size: Size,
    vectors: &Vectors,
    weights: &Weights,
) -> Result<()> {
    let [width, height] = size;
    for y in 0..height {
        for x in 0..width {
            let [old_x, old_y] = vectors.apply(x, y, size);
            let history = previous.read(bus, old_x, old_y)?;
            let weight = u32::from(weights.weight(x / 2, y / 2));
            let target = &mut current[(y * width + x) as usize];
            for (dst, src) in target.0.iter_mut().zip(history.0) {
                let value = u32::from(*dst) + weight * u32::from(src);
                *dst = ((value + weight.div_ceil(2)) / (weight + 1)) as u16;
            }
        }
    }
    Ok(())
}

impl Decoder<'_> {
    pub(super) fn mcfp_events(&self) -> u32 {
        let mut flags = 0;
        let channels = [
            0x2000, 0x2200, 0x2600, 0x2800, 0x2a00, 0x2c00, 0x3200, 0x3400, 0x3600, 0x3800, 0x3a00,
            0x4000, 0x4200, 0x4400,
        ];
        for t in self.transfers.iter() {
            if let Some(index) = channels.iter().position(|&gate| gate == t.gate.offset) {
                flags |= 1 << (index + 1);
            }
        }
        if self.word(r::MIXER) == 1 {
            flags |= 1 << 18;
        }
        if self.word(exynos_be::regs::OUTPUT) == 1 {
            flags |= 1 << 20;
        }
        flags |= (flags & 0x7000) << 9;
        flags & self.cfg.interrupts.enabled(self.cfg.block).auxiliary
    }

    fn vectors(&mut self, bus: &Bus, [w, h]: Size, previous: bool) -> Result<Vectors> {
        let motion = self.flag(r::MOTION)?;
        let x = self.word(r::SCALE);
        let y = self.word(r::SCALE.at(1, 4));
        if x > 2 || y > 3 || motion && !previous || self.word(r::VECTORS) != 0 {
            return Err(Error::History);
        }
        let enabled = [u32::from(previous), u32::from(!motion), u32::from(motion)];
        let size = w | (h << 16);
        let tile = [32 << x, 16 << y];
        let rows = h.div_ceil(tile[1]);
        let cols = w.div_ceil(tile[0]);
        let grid = w.div_ceil(32) | (h.div_ceil(16) << 16);
        let expected = [
            size,
            0,
            size,
            size,
            0,
            size,
            0,
            x | (y << 2),
            cols | (rows << 16),
            grid,
            1,
        ];
        if !self.same(r::GEOMATCH, &enabled) || !self.same(r::GEOMETRY, &expected) {
            return Err(Error::History);
        }
        let data = if motion {
            self.side(r::MOTION, [cols * 4, rows], true, false)?
                .read(bus)
        } else {
            Vec::new()
        };
        Ok(Vectors { data, tile })
    }

    fn weights(&mut self, bus: &Bus, [w, h]: Size, bits: u32) -> Result<Weights> {
        let shift = self.word(r::SHIFT_IN.at(3, 4));
        let image = 12 - bits;
        let fields = [u32::from(image == 0), image, u32::from(shift == 0), shift];
        if !matches!(shift, 0 | 4)
            || !self.same(r::SHIFT_IN, &fields)
            || !self.same(r::SHIFT_IN.at(4, 4), &fields)
        {
            return Err(Error::Packing);
        }
        let nibble = shift == 4;
        let bytes = if nibble {
            w.div_ceil(8) * 2
        } else {
            w.div_ceil(4) * 2
        };
        let size = [bytes, h / 2];
        let data = if self.flag(r::WEIGHTS)? {
            self.side(r::WEIGHTS, size, false, false)?.read(bus)
        } else {
            Vec::new()
        };
        let destination = if self.flag(r::UPDATE)? {
            Some(self.side(r::UPDATE, size, false, true)?)
        } else {
            None
        };
        Ok(Weights {
            nibble,
            bytes,
            data,
            destination,
        })
    }

    fn verify(&self, size: Size, previous: Option<Raster>, target: Option<Raster>) -> Result<u32> {
        let [w, h] = size;
        let roi = [0, w | (h << 15)];
        if !self.same(r::SENSOR, &size)
            || !self.same(r::FUSION, &roi)
            || !self.same(r::STITCH, &roi)
            || self.word(r::SHARE) != 1
            || self.word(r::MIXER.at(1, 4)) != 0
            || self.word(r::NR) != 0
            || self.word(r::NR_INPUT) != 0
        {
            return Err(Error::Register);
        }
        let read = previous.is_some();
        let write = target.is_some();
        let weights = self.flag(r::WEIGHTS)?;
        let update = self.flag(r::UPDATE)?;
        let phase = (self.flag(r::MIXER)?, self.word(r::MODE));
        let valid = match phase {
            (false, 0) => !read && !write && !weights && !update,
            (true, 0) => !read && write && !weights && !update,
            (true, 1) => read && write && !weights && update,
            (true, 2) => read && weights && write == update,
            _ => false,
        };
        if !valid || self.flag(r::WEIGHT_ENABLE)? != weights {
            return Err(Error::History);
        }
        let format = self.channel(r::PREVIOUS, dma::DATA_FORMAT);
        let output = self.channel(r::WRITE, dma::DATA_FORMAT);
        if read && write && format != output {
            return Err(Error::Packing);
        }
        let bits = if !read && !write {
            12
        } else {
            8 + (if read { format } else { output }) / 2
        };
        Ok(bits)
    }

    fn mcfp_statistics(
        &mut self,
        bus: &Bus,
        [w, h]: Size,
        live: bool,
        history: bool,
    ) -> Result<()> {
        if self.flag(r::SATURATION)? {
            if live {
                return Err(Error::Stream);
            }
            self.side(r::SATURATION, [w.div_ceil(8), h], false, false)?
                .fetch(bus);
        }
        let drc = self.flag(r::DRC)?;
        if self.flag(r::DRC.at(1, 0x200))? != drc || drc && !history {
            return Err(Error::History);
        }
        if drc {
            for i in 0..=1 {
                self.side(
                    r::DRC.at(i, 0x200),
                    [4 * (w / 16 + 1), h / 16 + 1],
                    false,
                    false,
                )?
                .fetch(bus);
            }
        }
        Ok(())
    }

    pub(super) fn mcfp(
        &mut self,
        bus: &mut Bus,
        input: Option<(Size, Input)>,
        id: u16,
    ) -> Result<Live> {
        let width = self.word(r::SIZE);
        let height = self.word(r::SIZE.at(1, 4));
        let size = [width, height];
        let live = input.is_some();
        if self.word(r::LIVE) != if live { 0x11 } else { 0 } {
            return Err(Error::Stream);
        }
        let mut pixels = self.source(bus, r::READ, size, input)?;
        let previous = self.pair(r::PREVIOUS, size, false, true)?;
        if self.pair(r::PREVIOUS.at(2, 0x200), size, false, true)? != previous {
            return Err(Error::History);
        }
        let target = self.pair(r::WRITE, size, true, true)?;
        let bits = self.verify(size, previous, target)?;
        let weights = self.weights(bus, size, bits)?;
        let vectors = self.vectors(bus, size, previous.is_some())?;
        self.mcfp_statistics(bus, size, live, previous.is_some())?;
        if let Some(reference) = previous {
            mix(bus, &mut pixels, reference, size, &vectors, &weights)?;
        }
        self.finish(bus, target, width, &pixels)?;
        weights.update(bus, width);
        Ok(Live {
            id,
            width,
            height,
            pixels,
            detail_lines: 0,
        })
    }
}
