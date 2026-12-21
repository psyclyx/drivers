//! Decode the committed live register file. Validate all DMA spans
//! before processing, including reverse history addresses.
use crate::{Error, Model, Result};
use exynos_lme::regs as r;
use hw::{Reg, Segment};
pub(super) struct Frame {
    pub width: u32,
    pub height: u32,
    pub pitch: u32,
    pub inputs: [Segment; 2],
    pub vectors: Segment,
    pub sad: Option<Segment>,
    pub history: [Segment; 2],
    pub first: bool,
    pub forward: bool,
    pub radius: [i32; 2],
    pub weights: [u32; 4],
    pub noise: i32,
}
fn overlaps(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
impl Frame {
    fn disjoint(&self) -> Result<()> {
        let mut blocks = self.inputs.to_vec();
        for out in [self.vectors, self.history[0], self.history[1]]
            .into_iter()
            .chain(self.sad)
        {
            if blocks.iter().any(|&other| overlaps(other, out)) {
                return Err(Error::Mapping);
            }
            blocks.push(out);
        }
        Ok(())
    }
}
impl Model {
    fn live(&self, reg: Reg<u32>) -> u32 {
        self.word(reg.at(1, r::DIRECT))
    }
    fn port(&self, base: Reg<u32>, delta: usize) -> u32 {
        self.live(base.at(delta, 1))
    }
    fn source(&self, index: usize, width: u32, height: u32, pitch: u32) -> Result<Segment> {
        if self.live(r::IMAGE.at(index, 12)) != width | (height << 11)
            || self.live(r::PITCH.at(index, 12)) != pitch
            || self.live(r::ORIGIN.at(index, 4)) != 0
            || self.live(r::PIXEL.at(index, 4)) != 64
        {
            return Err(Error::Control);
        }
        let addr = u64::from(self.live(r::INPUT.at(index, 12)));
        Ok(self.maps.plane(addr, pitch, width, height)?)
    }
    fn motion_port(&self, base: Reg<u32>, bytes: u32, rows: u32) -> Result<u32> {
        let read = |delta| self.port(base, delta);
        let (burst, direction, padding) = match base.offset {
            0x900 => (4, 0, 0x424),
            0xb00 => (4, 0, 0x404),
            0x700 => (2, 1, 0),
            0xd00 => (3, 1, 0),
            _ => return Err(Error::Control),
        };
        if read(0) != 1
            || read(8) != burst
            || read(0xc) != bytes
            || read(0x18) != rows
            || read(0x20) != bytes
            || read(0x28) != direction
            || read(0x5c) != if direction == 1 { 8 } else { 16 }
            || read(0x60) != padding
            || read(0xc0) != 0
        {
            return Err(Error::Mapping);
        }
        if base != r::SAD_OUT && (read(0x68) != 0 || read(0x6c) != 1) {
            return Err(Error::Mapping);
        }
        if base == r::HISTORY_IN {
            if read(0x34) != bytes || read(0x7c) != 2 {
                return Err(Error::Mapping);
            }
        } else if read(0x7c) != 3 || read(0xbc) != 32 {
            return Err(Error::Mapping);
        }
        if direction == 1 && read(0x11c) != 0x103 {
            return Err(Error::Mapping);
        }
        Ok(read(4))
    }
    fn output(&self, base: Reg<u32>, pitch: u32, rows: u32) -> Result<Segment> {
        let addr = self.motion_port(base, pitch, rows)?;
        Ok(self.maps.plane(u64::from(addr), pitch, pitch, rows)?)
    }
    fn history(&self, width: u32, height: u32) -> Result<[Segment; 2]> {
        let pitch = 2 * width.div_ceil(16);
        let lines = height.div_ceil(16);
        let tail = (lines - 1) * pitch;
        let read = self.motion_port(r::HISTORY_IN, pitch, lines)?;
        let first = self.port(r::HISTORY_IN, 0x100);
        let second = self.motion_port(r::HISTORY_OUT, pitch, lines)?;
        let write = self.port(r::HISTORY_OUT, 0x100);
        if first.checked_add(tail) != Some(write) || second.checked_add(tail) != Some(read) {
            return Err(Error::Mapping);
        }
        let plane = |base: u32| self.maps.plane(u64::from(base), pitch, pitch, lines);
        Ok([plane(first)?, plane(second)?])
    }
    fn costs(&self) -> Result<[u32; 4]> {
        let flags = self.live(r::METRIC);
        let raw = self.live(r::WEIGHT);
        let weights = [4, 1, 2, 8].map(|bit| {
            let shift = match bit {
                4 => 0,
                1 => 4,
                2 => 8,
                _ => 12,
            };
            if flags & bit == 0 {
                0
            } else {
                (raw >> shift) & 15
            }
        });
        if flags > 15 || weights == [0; 4] {
            return Err(Error::Control);
        }
        Ok(weights)
    }
    pub(super) fn decode(&self) -> Result<Frame> {
        let extent = self.live(r::SIZE);
        let (width, height) = (extent & 2047, extent >> 11);
        if width < 16 || !(16..=2047).contains(&height) || width * height > self.cfg.limit {
            return Err(Error::Size);
        }
        let mode = self.live(r::MV_MODE);
        let gap = (15 * width / 100).div_ceil(16);
        if self.live(r::CACHE) != 0x11c
            || self.live(r::CACHE_IN) != 1
            || self.live(r::PREFETCH) != 128 | gap
            || mode & 1 == 0
            || self.live(r::READ_LENGTH) != 11
            || self.live(r::WRITE_LENGTH) != 16
        {
            return Err(Error::Control);
        }
        let pitch = width.next_multiple_of(16);
        let inputs = [
            self.source(0, width, height, pitch)?,
            self.source(1, width, height, pitch)?,
        ];
        let cols = width.div_ceil(8);
        let rows = height.div_ceil(4);
        let vectors = self.output(r::MV_OUT, 4 * cols, rows)?;
        let sad = if self.live(r::SAD_OUT) == 0 {
            None
        } else {
            Some(self.output(r::SAD_OUT, 2 * cols, rows)?)
        };
        let history = self.history(width, height)?;
        let raw = self.live(r::SEARCH);
        let search = [raw & 255, raw >> 8];
        if search.iter().any(|v| !(16..=128).contains(v)) {
            return Err(Error::Control);
        }
        let radius = search.map(|n| n.min(u32::from(self.cfg.radius.min(32))).cast_signed());
        let frame = Frame {
            width,
            height,
            pitch,
            inputs,
            vectors,
            sad,
            history,
            first: mode & 2 != 0,
            forward: mode & 4 != 0,
            radius,
            weights: self.costs()?,
            noise: ((self.live(r::WEIGHT) >> 16) & 127).cast_signed(),
        };
        frame.disjoint()?;
        Ok(frame)
    }
}
