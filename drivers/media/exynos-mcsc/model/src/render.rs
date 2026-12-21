//! Frame-level processing, color conversion and mirroring.
use crate::{
    Error, Processor, Result,
    filter::Image,
    surface::{Surface, Writer},
};
use blit_model::Sample;
use exynos_mcsc::{Masks, regs as r};
use hw::Segment;
use pablo_cmdq_model::{Registers, Shot};
use sim::Ctx;

fn code(value: u16) -> i64 {
    (i64::from(value) * 1023 + 32767) / 65535
}
fn level(value: i64) -> u16 {
    ((value.clamp(0, 1023) * 65535 + 511) / 1023).cast_unsigned() as u16
}
fn gain(pair: u32, upper: bool) -> i64 {
    let raw = if upper { pair >> 16 } else { pair };
    i64::from((raw << 17).cast_signed() >> 17)
}
struct Color {
    y: u32,
    chroma: [u32; 2],
    limits: [u32; 2],
}
impl Color {
    fn from_regs(regs: &Registers, index: usize) -> Result<Self> {
        let limits = [r::CLIP_Y, r::CLIP_C].map(|w| regs.read(w.at(index, 0x100)));
        if limits
            .iter()
            .any(|&v| v & 0xffff > v >> 16 || v >> 16 > 1023)
        {
            return Err(Error::Format);
        }
        Ok(Self {
            y: regs.read(r::LUMA.at(index, 0x100)),
            chroma: [r::CB, r::CR].map(|w| regs.read(w.at(index, 0x100))),
            limits,
        })
    }
    fn apply(&self, sample: &mut Sample) {
        let [y, cb, cr, _] = sample.0.map(code);
        let clip = |v: i64, limits: u32| {
            level(v.clamp(i64::from(limits & 65535), i64::from(limits >> 16)))
        };
        sample.0[0] = clip(
            ((y * i64::from(self.y & 0x3fff) + 512) >> 10) + i64::from(self.y >> 16),
            self.limits[0],
        );
        for (i, &row) in self.chroma.iter().enumerate() {
            let op = (cb - 512) * gain(row, false) + (cr - 512) * gain(row, true);
            sample.0[i + 1] = clip(((op + 512) >> 10) + 512, self.limits[1]);
        }
    }
}
struct Matrix {
    alpha: u16,
    offset: i64,
    terms: [[i64; 3]; 3],
}
impl Matrix {
    fn from_regs(regs: &Registers, index: usize) -> Self {
        let mut terms = [[0; 3]; 3];
        for (i, row) in terms.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                let k = 3 * i + j;
                let pair = regs.read(r::RGB_COEFFICIENT.at(k / 2, 4));
                let word = if k % 2 == 0 && k < 8 {
                    pair >> 16
                } else {
                    pair
                };
                *v = i64::from((word as u16).cast_signed());
            }
        }
        Self {
            alpha: u16::from(regs.read(r::ALPHA.at(index, 0x200)) as u8) * 257,
            offset: i64::from(regs.read(r::RGB_OFFSET) & 1023),
            terms,
        }
    }
    fn apply(&self, sample: &mut Sample) {
        let [y, cb, cr, _] = sample.0.map(code);
        for (i, &[a, b, c]) in self.terms.iter().enumerate() {
            let value = (y - self.offset) * a + (cb - 512) * b + (cr - 512) * c;
            sample.0[i] = level((value + 256) >> 9);
        }
        sample.0[3] = self.alpha;
    }
}
impl Image {
    fn convert(
        &mut self,
        regs: &Registers,
        index: usize,
        rgb: bool,
        flags: &mut Masks,
    ) -> Result<()> {
        if regs.read(r::BCHS.at(index, 0x100)) != 0 {
            let color = Color::from_regs(regs, index)?;
            for p in &mut self.pixels {
                color.apply(p);
            }
            flags.auxiliary |= 1 << (26 + index);
        }
        if rgb {
            let matrix = Matrix::from_regs(regs, index);
            for p in &mut self.pixels {
                matrix.apply(p);
            }
        }
        if regs.read(r::CONV420.at(index, 0x100)) != 0 {
            flags.auxiliary |= 1 << (21 + index);
        }
        let flip = regs.read(r::FLIP.at(index, 0x200));
        if flip & 2 != 0 {
            self.pixels.reverse();
        }
        if matches!(flip, 1 | 2) {
            for line in self.pixels.chunks_exact_mut(self.width as usize) {
                line.reverse();
            }
        }
        Ok(())
    }
}

impl Processor {
    fn source(&mut self, regs: &Registers) -> Result<(Image, u32)> {
        let width = regs.read(r::IN_WIDTH);
        let height = regs.read(r::IN_HEIGHT);
        if !(16..=8192).contains(&width)
            || !(16..=65535).contains(&height)
            || (width | height) & 1 != 0
            || regs.read(r::FIFO) != 1
            || regs.read(r::DJAG_SIZE) != (width << 16) | height
            || regs.read(r::PREFILTER_SIZE) != (width << 16) | height
            || regs.read(pablo_cmdq::regs::IP_USE_OTF_PATH) != 1
        {
            return Err(Error::Stream);
        }
        let cfg = regs.read(r::FIFO_CONFIG);
        if cfg & 0x60 == 0x60 {
            return Image::generate(width, height, self.cfg.limit, (cfg >> 16) as u8)
                .map(|i| (i, 0));
        }
        let (image, lines) = self.input.pop_front().ok_or(Error::Stream)?;
        if [width, height] != [image.width, image.height] {
            return Err(Error::Stream);
        }
        Ok((image, lines))
    }
    pub(super) fn process(
        &mut self,
        cx: &mut Ctx,
        regs: &Registers,
        shot: Shot,
        flags: &mut Masks,
    ) -> Result<()> {
        let (source, lines) = self.source(regs)?;
        let (source, detail) = self.recompose(cx, regs, source, lines)?;
        if shot.index > 0 && regs.read(r::FRO) == 0 {
            return Err(Error::Format);
        }
        let mut active = Vec::new();
        let mut occupied: Vec<Segment> = Vec::new();
        if let Some(region) = detail {
            occupied.push(region);
            flags.auxiliary |= (1 << 1) | (1 << 10);
        }
        let mut cursor = 0;
        for i in 0..5 {
            let enabled = regs.read(r::WRITE.at(i, 0x200));
            if enabled != regs.read(r::POLY_CTRL.at(i, 0x100)) {
                return Err(Error::Format);
            }
            if enabled == 0 {
                continue;
            }
            let writer = Writer {
                regs,
                maps: &self.maps,
                index: i,
                slot: shot.index,
            };
            let target = writer.bind()?;
            if matches!(target, Surface::Compressed { .. }) {
                if regs.read(r::SRAM.at(i, 0x20)) != cursor {
                    return Err(Error::Format);
                }
                cursor += writer.size()[0].next_multiple_of(32);
                if cursor > 9216 {
                    return Err(Error::Format);
                }
            }
            for segment in target.segments().into_iter().filter(|s| s.len > 0) {
                if occupied
                    .iter()
                    .any(|s| s.addr.0 < segment.end() && segment.addr.0 < s.end())
                {
                    return Err(Error::Address);
                }
                occupied.push(segment);
            }
            active.push((writer, target));
        }
        if active.is_empty() {
            return Err(Error::Format);
        }
        for (writer, target) in active {
            let index = writer.index;
            let mut image = source.filter(regs, index, false, self.cfg.limit)?;
            flags.auxiliary |= 1 << (11 + index);
            if index < 3 && regs.read(r::POST_CTRL.at(index, 0x100)) != 0 {
                image = image.filter(regs, index, true, self.cfg.limit)?;
                flags.auxiliary |= 1 << (16 + index);
            }
            if [image.width, image.height] != writer.size() {
                return Err(Error::Geometry);
            }
            image.convert(regs, index, writer.rgb(), flags)?;
            target.store(cx, &image, index as u8, shot.index, self.encoder)?;
            flags.auxiliary |= 1 << (2 + index);
        }
        Ok(())
    }
}
