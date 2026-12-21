//! Reconstruct luma from the high-frequency DMA surface.
//! The simulation uses nearest-neighbour expansion plus signed 8-bit
//! residuals. Silicon edge filtering and sample coding are unmodeled.
use crate::{Error, Processor, Result, filter::Image};
use exynos_mcsc::regs as r;
use hw::{Reg, Segment};
use pablo_cmdq::{dma, wire::Addressing};
use pablo_cmdq_model::Registers;
use sim::Bus;

impl Processor {
    pub(super) fn recompose(
        &self,
        bus: &Bus,
        regs: &Registers,
        live: Image,
        lines: u32,
    ) -> Result<(Image, Option<Segment>)> {
        let dma = |rel: Reg<u32>| regs.read(Reg::new(r::HF.offset + rel.offset));
        if dma(dma::ENABLE) == 0 {
            if lines != 0
                || dma(dma::VOTF_EN) != 0
                || regs.read(r::DJAG) != 0
                || regs.read(r::RECOM_CTRL) != 0
            {
                return Err(Error::Detail);
            }
            return Ok((live, None));
        }
        let w = dma(dma::WIDTH);
        let h = dma(dma::HEIGHT);
        let pitch = dma(dma::IMG_STRIDE);
        if !(16..=8192).contains(&w)
            || !(16..16384).contains(&h)
            || (w | h) & 1 != 0
            || w <= live.width
            || h <= live.height
            || w * 2 > live.width * 5
            || w * live.height != live.width * h
            || pitch != w.next_multiple_of(16)
        {
            return Err(Error::Geometry);
        }
        let step = ((u64::from(live.width) << 20) / u64::from(w)) as u32;
        let source = (live.width << 16) | live.height;
        let target = (w << 16) | h;
        let weight = regs.read(r::RECOM_WEIGHT);
        if lines != h
            || dma(dma::ENABLE) != 1
            || dma(dma::VOTF_EN) != 1
            || dma(dma::BUSINFO) != 0x70
            || dma(dma::COMP_CONTROL) != 0
            || dma(dma::DATA_FORMAT) != 0
            || dma(dma::HEADER_STRIDE) != 16
            || regs.read(r::DJAG) != 0x403
            || regs.read(r::RECOM_CTRL) != 1
            || weight >= 4096
            || [0, source, target, step, step, 0, 0, 1]
                .into_iter()
                .enumerate()
                .any(|(i, word)| regs.read(r::DJAG_PS.at(i, 4)) != word)
            || [target, 0, target]
                .into_iter()
                .enumerate()
                .any(|(i, word)| regs.read(r::RECOM_WEIGHT.at(i + 1, 4)) != word)
        {
            return Err(Error::Detail);
        }
        let address = regs
            .image(r::HF, Addressing::Bits36, 0, 0)
            .ok_or(Error::Address)?;
        if !address.0.is_multiple_of(16)
            || regs.header(r::HF, Addressing::Bits36, 0, 0) != Some(address)
        {
            return Err(Error::Address);
        }
        let memory = self.maps.range(address.0, u64::from(pitch * h))?;
        if (w * h) as usize > self.cfg.limit {
            return Err(Error::Overflow);
        }
        let mut row = vec![0; w as usize];
        let raster = Image::produce(w, h, self.cfg.limit, |x, y| {
            if x == 0 {
                bus.read(address.offset(u64::from(y * pitch)), &mut row);
            }
            let mut base = live.get(x * live.width / w, y * live.height / h);
            let residual = i32::from(row[x as usize].cast_signed());
            let change = residual * 257 * weight.cast_signed() / 1024;
            base.0[0] = (i32::from(base.0[0]) + change)
                .clamp(0, 65535)
                .cast_unsigned() as u16;
            base
        })?;
        Ok((raster, Some(memory)))
    }
}
