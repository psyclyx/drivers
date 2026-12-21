//! Decode image, sideband and FIFO transactions from applied MMIO.
use crate::{Error, Input, ModelConfig, Result, Size, count};
use blit_model::{Alignment, Format, Mappings, Raster, Sample};
use exynos_be::{
    Block,
    regs::{self as r, rgbp},
};
use hw::{BusAddr, Reg, Segment};
use pablo_cmdq::{dma, regs as q, wire::Addressing};
use pablo_cmdq_model::Registers;
use sim::Bus;

/// One enabled DMA channel. Multiple readers may cover the same memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer {
    /// Channel enable register.
    pub gate: Reg<u32>,
    /// Device-visible memory including row padding.
    pub memory: Segment,
    /// Active bytes per row.
    pub bytes: u32,
    /// Number of rows.
    pub rows: u32,
    /// Distance between successive rows.
    pub pitch: u32,
    /// This channel writes to memory.
    pub write: bool,
}
impl Transfer {
    pub(super) fn row(self, y: u32) -> BusAddr {
        self.memory
            .addr
            .offset(u64::from(y) * u64::from(self.pitch))
    }
    pub(super) fn read(self, bus: &Bus) -> Vec<u8> {
        let mut data = vec![0; self.bytes as usize * self.rows as usize];
        for (y, row) in data.chunks_exact_mut(self.bytes as usize).enumerate() {
            bus.read(self.row(y as u32), row);
        }
        data
    }
    pub(super) fn fetch(self, bus: &Bus) {
        let mut row = vec![0; self.bytes as usize];
        for y in 0..self.rows {
            bus.read(self.row(y), &mut row);
        }
    }
}

pub(super) struct Decoder<'a> {
    pub regs: &'a Registers,
    pub maps: &'a Mappings,
    pub cfg: ModelConfig,
    pub transfers: &'a mut Vec<Transfer>,
}

pub(super) fn unpack(word: u32) -> Size {
    [word >> 16, word & 65535]
}

impl Decoder<'_> {
    pub(super) fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs.read(reg)
    }
    pub(super) fn flag(&self, reg: Reg<u32>) -> Result<bool> {
        match self.word(reg) {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(Error::Register),
        }
    }
    pub(super) fn same(&self, reg: Reg<u32>, words: &[u32]) -> bool {
        words
            .iter()
            .enumerate()
            .all(|(i, &word)| self.word(reg.at(i, 4)) == word)
    }
    pub(super) fn channel(&self, gate: Reg<u32>, field: Reg<u32>) -> u32 {
        self.word(Reg::new(gate.offset + field.offset))
    }

    pub(super) fn fifo(&self) -> Result<(bool, bool)> {
        let input = self.flag(r::INPUT)?;
        let output = self.flag(r::OUTPUT)?;
        let blank = if self.cfg.block == Block::Mcfp {
            46
        } else {
            45
        };
        let config = match self.cfg.block {
            Block::Rgbp => 0x19,
            Block::Mcfp => 0x18 | u32::from(input),
            Block::Yuvp => 0x1b,
        };
        if self.word(q::IP_USE_OTF_PATH) != u32::from(input) | (u32::from(output) << 16)
            || self.flag(q::IP_USE_CINFIFO_NEW_FRAME_IN)? != input
            || self.word(r::INPUT_CONFIG) != config
            || self.word(r::OUTPUT_CONFIG) != 0x38
            || !self.same(r::INPUT_VBLANK, &[32, blank])
            || !self.same(r::OUTPUT_VBLANK, &[32, blank])
        {
            return Err(Error::Stream);
        }
        Ok((input, output))
    }

    fn bind(
        &mut self,
        gate: Reg<u32>,
        size: Size,
        bytes: u32,
        pitch: u32,
        write: bool,
    ) -> Result<Transfer> {
        let [width, rows] = size;
        let detail = self.cfg.block == Block::Rgbp && gate == rgbp::DETAIL;
        let field = |reg| self.channel(gate, reg);
        if !self.flag(gate)?
            || field(dma::WIDTH) != width
            || field(dma::HEIGHT) != rows
            || field(dma::IMG_STRIDE) != pitch
        {
            return Err(Error::Geometry);
        }
        if field(dma::BUSINFO) != if detail { 0x40 } else { 0 }
            || field(dma::COMP_CONTROL) != 0
            || field(dma::VOTF_EN) != u32::from(detail)
        {
            return Err(Error::Register);
        }
        let addr = self
            .regs
            .image(gate, Addressing::Bits32, 0, 0)
            .ok_or(Error::Address)?;
        let len = u64::from(pitch) * u64::from(rows);
        if addr.0 % 16 != 0 || addr.0 + len > 1 << 32 {
            return Err(Error::Address);
        }
        let memory = self.maps.range(addr.0, len)?;
        for used in self.transfers.iter() {
            if (write || used.write)
                && memory.addr.0 < used.memory.end()
                && used.memory.addr.0 < memory.end()
            {
                return Err(Error::Address);
            }
        }
        let t = Transfer {
            gate,
            memory,
            bytes,
            rows,
            pitch,
            write,
        };
        self.transfers.push(t);
        Ok(t)
    }

    pub(super) fn side(
        &mut self,
        gate: Reg<u32>,
        [width, rows]: Size,
        tight: bool,
        write: bool,
    ) -> Result<Transfer> {
        if width == 0 || width > 65535 || rows == 0 || rows >= 16384 {
            return Err(Error::Geometry);
        }
        if (width * rows) as usize > self.cfg.limit.saturating_mul(4) {
            return Err(Error::Overflow);
        }
        if self.channel(gate, dma::DATA_FORMAT) != 0 {
            return Err(Error::Packing);
        }
        let pitch = if tight {
            width
        } else {
            width.next_multiple_of(16)
        };
        self.bind(gate, [width, rows], width, pitch, write)
    }

    pub(super) fn pair(
        &mut self,
        gate: Reg<u32>,
        size: Size,
        write: bool,
        history: bool,
    ) -> Result<Option<Raster>> {
        let [width, height] = size;
        let uv = gate.at(1, 0x200);
        if self.flag(gate)? != self.flag(uv)? {
            return Err(Error::Packing);
        }
        if !self.flag(gate)? {
            return Ok(None);
        }
        let code = self.channel(gate, dma::DATA_FORMAT);
        if self.channel(uv, dma::DATA_FORMAT) != code || history && !code.is_multiple_of(4) {
            return Err(Error::Packing);
        }
        let (format, depth) = match code {
            0 => (
                Format::Semi {
                    horizontal: 2,
                    vertical: 1,
                    reverse: false,
                    ten: false,
                },
                8,
            ),
            4..=6 | 8..=10 => {
                let bits = if code < 8 { 10 } else { 12 };
                if bits == 12 && self.cfg.block == Block::Yuvp {
                    return Err(Error::Packing);
                }
                let alignment = match code % 4 {
                    0 => Alignment::Packed,
                    1 => Alignment::High,
                    _ => Alignment::Low,
                };
                (
                    Format::HighDepth {
                        bits,
                        alignment,
                        vertical: 1,
                        reverse: false,
                    },
                    if alignment == Alignment::Packed {
                        u32::from(bits)
                    } else {
                        16
                    },
                )
            }
            _ => return Err(Error::Packing),
        };
        let bytes = (width * depth).div_ceil(8);
        let pitch = bytes.next_multiple_of(16);
        let y = self.bind(gate, size, bytes, pitch, write)?;
        let c = self.bind(uv, size, bytes, pitch, write)?;
        let addr = [y.memory.addr.0, c.memory.addr.0, 0, 0];
        Ok(Some(Raster::bind(
            self.maps,
            format,
            addr,
            [pitch, pitch, 0, 0],
            width,
            height,
        )?))
    }

    pub(super) fn source(
        &mut self,
        bus: &Bus,
        gate: Reg<u32>,
        size: Size,
        stream: Option<(Size, Input)>,
    ) -> Result<Vec<Sample>> {
        let len = count(size, self.cfg.limit)?;
        match (self.pair(gate, size, false, false)?, stream) {
            (Some(raster), None) => {
                let width = size[0] as usize;
                (0..len)
                    .map(|i| {
                        raster
                            .read(bus, (i % width) as u32, (i / width) as u32)
                            .map_err(Error::from)
                    })
                    .collect()
            }
            (None, Some((shape, Input::Yuv(pixels)))) if shape == size => Ok(pixels),
            _ => Err(Error::Stream),
        }
    }

    pub(super) fn finish(
        &self,
        bus: &mut Bus,
        target: Option<Raster>,
        width: u32,
        pixels: &[Sample],
    ) -> Result<()> {
        if let Some(raster) = target {
            for (i, &p) in pixels.iter().enumerate() {
                raster.write(bus, i as u32 % width, i as u32 / width, p)?;
            }
        } else if !self.flag(r::OUTPUT)? {
            return Err(Error::Stream);
        }
        Ok(())
    }
}
