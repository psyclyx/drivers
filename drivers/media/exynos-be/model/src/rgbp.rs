//! Deterministic Bayer interpolation, color conversion and detail decomposition.
//! The detail plane contains signed luma differences from the lower-frequency
//! image. These semantics agree with the MCSC model's unity recomposition.
use crate::{
    Error, Input, Live, Result, Size, count,
    decode::{Decoder, unpack},
};
use blit_model::Sample;
use exynos_be::regs::{self, rgbp as r};
use pablo_cmdq::dma;
use sim::Bus;

fn sample(rgb: [i32; 3]) -> Sample {
    let [r, g, b] = rgb;
    let luma = (299 * r + 587 * g + 114 * b + 500) / 1000;
    let cb = 32768 + (b - luma) * 564 / 1000;
    let cr = 32768 + (r - luma) * 713 / 1000;
    Sample([luma, cb, cr, 65535].map(|v| v.clamp(0, 65535).cast_unsigned() as u16))
}

fn demosaic(raw: &[u16], [width, height]: Size, pattern: [usize; 4]) -> Vec<Sample> {
    let color = |x, y| pattern[((y & 1) * 2 + (x & 1)) as usize];
    let mut out = Vec::with_capacity(raw.len());
    for y in 0..height {
        for x in 0..width {
            let mut rgb = [0; 3];
            let mut n = [0; 3];
            for row in y.saturating_sub(1)..=(y + 1).min(height - 1) {
                for column in x.saturating_sub(1)..=(x + 1).min(width - 1) {
                    let index = color(column, row);
                    rgb[index] += i32::from(raw[(row * width + column) as usize]);
                    n[index] += 1;
                }
            }
            for (level, count) in rgb.iter_mut().zip(n) {
                *level = (*level + count / 2) / count;
            }
            rgb[color(x, y)] = i32::from(raw[(y * width + x) as usize]);
            out.push(sample(rgb));
        }
    }
    out
}

fn reduce(all: &[Sample], [w, h]: Size, [width, height]: Size) -> Vec<Sample> {
    let mut out = Vec::with_capacity((width * height) as usize);
    for row in 0..height {
        for x in (0..width).step_by(2) {
            let pair = [x, x + 1].map(|i| all[(row * h / height * w + i * w / width) as usize]);
            let mut samples = pair;
            for k in [1, 2] {
                let mean = (u32::from(pair[0].0[k]) + u32::from(pair[1].0[k])).div_ceil(2) as u16;
                samples[0].0[k] = mean;
                samples[1].0[k] = mean;
            }
            out.extend_from_slice(&samples);
        }
    }
    out
}

fn ratio(a: u32, b: u32) -> u32 {
    ((u64::from(a) << 20) / u64::from(b)) as u32
}

impl Decoder<'_> {
    fn mosaic(&self) -> Result<[usize; 4]> {
        let order = self.word(r::DEMOSAIC_ORDER);
        if [r::DNS_ORDER, r::SAT_ORDER, r::DTP_ORDER]
            .iter()
            .any(|&reg| self.word(reg) != order)
            || [
                r::DEMOSAIC_BYPASS,
                r::PATTERN,
                r::SUBSAMPLE_BYPASS,
                r::COLOR_BYPASS,
                r::REPLAY,
                r::REPLAY.at(1, 0x200),
                r::FLAGS,
                r::REPLACE,
                r::REPLACE.at(1, 0x200),
                r::MUX,
                r::SATURATION,
                r::SBWC,
            ]
            .iter()
            .any(|&reg| self.word(reg) != 0)
            || self.word(r::DEMUX) != 0x303
            || self.word(r::HBLANK) != 45
        {
            return Err(Error::Register);
        }
        match order {
            0 => Ok([1, 0, 2, 1]),
            1 => Ok([0, 1, 1, 2]),
            2 => Ok([2, 1, 1, 0]),
            3 => Ok([1, 2, 0, 1]),
            _ => Err(Error::Packing),
        }
    }

    fn detail(
        &mut self,
        bus: &mut Bus,
        source: Size,
        full: &[Sample],
        live: &mut Live,
    ) -> Result<()> {
        let enabled = self.flag(r::DETAIL)?;
        if self.flag(r::EXPAND)? != enabled
            || self.flag(r::DECOMP_BYPASS)? == enabled
            || self.channel(r::DETAIL, dma::VOTF_EN) != u32::from(enabled)
        {
            return Err(Error::Detail);
        }
        if !enabled {
            return Ok(());
        }
        let [w, h] = source;
        if !self.flag(regs::OUTPUT)?
            || w <= live.width
            || w * 2 > live.width * 5
            || w * live.height != live.width * h
            || !self.same(
                r::RESTORE,
                &[w << 16 | h, ratio(live.width, w), ratio(live.height, h)],
            )
            || self.word(r::DECOMP_SIZE) != h << 16 | w
        {
            return Err(Error::Detail);
        }
        let transfer = self.side(r::DETAIL, source, false, true)?;
        let mut row = vec![0; w as usize];
        for y in 0..h {
            for x in 0..w {
                let i = (y * live.height / h * live.width + x * live.width / w) as usize;
                let original = i32::from(full[(y * w + x) as usize].0[0]);
                let base = i32::from(live.pixels[i].0[0]);
                let diff = original - base;
                let code = (diff + diff.signum() * 128) / 257;
                row[x as usize] = (code.clamp(-128, 127) as i8).cast_unsigned();
            }
            bus.write(transfer.row(y), &row);
            live.detail_lines += 1;
        }
        Ok(())
    }

    pub(super) fn rgbp(
        &mut self,
        bus: &mut Bus,
        input: Option<(Size, Input)>,
        id: u16,
    ) -> Result<Live> {
        let Some((source, Input::Bayer(raw))) = input else {
            return Err(Error::Stream);
        };
        let order = self.mosaic()?;
        let [w, h] = source;
        let target_word = self.word(r::SIZE.at(1, 4));
        let [width, height] = unpack(target_word);
        count([width, height], self.cfg.limit)?;
        let source_word = self.word(r::SIZE);
        let bypass = if source_word == target_word { 0x101 } else { 0 };
        if unpack(source_word) != source
            || width > w
            || height > h
            || w > width * 4
            || h > height * 4
            || !self.same(r::DTP_SIZE, &source)
            || !self.same(r::LIVE_CROP, &[1, 0, source_word])
            || !self.same(r::SCALER, &[bypass, 1 << 24, 0, 0])
            || !self.same(r::REDUCE, &[target_word, ratio(w, width), ratio(h, height)])
        {
            return Err(Error::Geometry);
        }
        let target = self.pair(r::WRITE, [width, height], true, false)?;
        let full = demosaic(&raw, source, order);
        let pixels = reduce(&full, source, [width, height]);
        let mut frame = Live {
            id,
            width,
            height,
            pixels,
            detail_lines: 0,
        };
        self.detail(bus, source, &full, &mut frame)?;
        self.finish(bus, target, width, &frame.pixels)?;
        Ok(frame)
    }
}
