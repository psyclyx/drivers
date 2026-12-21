//! YUVP image routing and consumption of algorithm side inputs.
//! Pixel values pass through unchanged. Tuning curves are opaque.
use crate::{
    Error, Input, Live, Result, Size,
    decode::{Decoder, unpack},
};
use exynos_be::regs::{self, yuvp as r};
use pablo_cmdq::dma;
use sim::Bus;

impl Decoder<'_> {
    fn segmentation(&mut self, bus: &Bus, consumers: u32) -> Result<()> {
        if self.flag(r::SEGMENT)? != (consumers != 0) {
            return Err(Error::Stream);
        }
        for (consumer, reg, bit, bypass) in [
            (1, r::NR_SEG, 0, r::NR_BYPASS),
            (2, r::CCM_SEG, 0, r::CCM_BYPASS),
            (4, r::SHARPEN_SEG, 2, r::SHARPEN_BYPASS),
        ] {
            let enabled = consumers & consumer != 0;
            if ((self.word(reg) >> bit) & 1 != 0) != enabled || enabled && self.flag(bypass)? {
                return Err(Error::Register);
            }
        }
        if consumers != 0 {
            let size = [dma::WIDTH, dma::HEIGHT].map(|f| self.channel(r::SEGMENT, f));
            self.side(r::SEGMENT, size, true, false)?.fetch(bus);
        }
        Ok(())
    }

    fn statistics(&mut self, bus: &Bus) -> Result<()> {
        let clahe = self.flag(r::HIST)?;
        let drc = self.flag(r::DRC)?;
        let second = r::DRC.at(1, 0x200);
        if self.flag(r::CLAHE_BYPASS)? == clahe
            || self.flag(r::DIST_BYPASS)? == drc
            || self.flag(r::TMC_BYPASS)? == drc
            || self.flag(second)? != (drc && self.word(r::GRID_COUNT) == 2)
            || self.word(r::DIST_STRIP) != 0
            || self.word(r::TMC_STRIP) != 0
        {
            return Err(Error::Register);
        }
        if clahe {
            let count = self.channel(r::HIST, dma::HEIGHT);
            self.side(r::HIST, [1024, count], true, false)?.fetch(bus);
        }
        if drc {
            let w = self.word(r::GRID);
            let h = self.word(r::GRID.at(1, 4));
            if !(1..512).contains(&w)
                || !(1..512).contains(&h)
                || !(1..=2).contains(&self.word(r::GRID_COUNT))
            {
                return Err(Error::Geometry);
            }
            let primary = self.side(r::DRC, [w * 4, h], true, false)?;
            primary.fetch(bus);
            if self.flag(second)? {
                let other = self.side(second, [w * 4, h], true, false)?;
                if other.memory != primary.memory {
                    return Err(Error::Address);
                }
                other.fetch(bus);
            }
        }
        Ok(())
    }

    pub(super) fn yuvp(
        &mut self,
        bus: &mut Bus,
        input: Option<(Size, Input)>,
        id: u16,
    ) -> Result<Live> {
        let size = self.word(r::SIZE);
        let [width, height] = unpack(size);
        let demux = self.word(r::DEMUX);
        let live = self.flag(regs::OUTPUT)?;
        let writer = self.flag(r::WRITE)?;
        if self.word(r::MUX) != u32::from(input.is_none())
            || self.flag(r::AUX_OUTPUT)?
            || demux & !0x70000 != u32::from(live) | (u32::from(writer) << 1) | 0x100
        {
            return Err(Error::Stream);
        }
        if !self.same(r::CROP, &[1, 0, size])
            || !self.same(r::CLAHE_SIZE, &[height << 16 | width, 0, 0])
        {
            return Err(Error::Geometry);
        }
        let pixels = self.source(bus, r::READ, [width, height], input)?;
        let target = self.pair(r::WRITE, [width, height], true, false)?;
        self.segmentation(bus, demux >> 16)?;
        self.statistics(bus)?;
        self.finish(bus, target, width, &pixels)?;
        Ok(Live {
            id,
            width,
            height,
            pixels,
            detail_lines: 0,
        })
    }
}
