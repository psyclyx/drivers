//! HALO power and active sequences, packed MSB first into 24-bit
//! payloads of 32-bit bus words. linux: cs40l26_wseq_read,
//! cs40l26_wseq_write and cl_dsp_memchunk_write.
use crate::{Error, Invalid, Result};
use cirrus_dsp::Register;
/// Power sequencing instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// Full address and data.
    Full(u32, u32),
    /// Low address byte and full data.
    Short(u8, u32),
    /// 24-bit address and low data half.
    Low(u32, u16),
    /// 24-bit address and high data half.
    High(u32, u16),
    /// Terminator.
    End,
}

const BAD: Error = Error::Invalid(Invalid::Sequence);
const SPACE: Error = Error::Invalid(Invalid::Space);
fn word(src: &[u8], i: usize) -> Result<u32> {
    let bytes = src.get(i * 4..i * 4 + 4).ok_or(BAD)?;
    let v = u32::from_be_bytes(bytes.try_into().map_err(|_| BAD)?);
    if v > 0x00ff_ffff {
        return Err(BAD);
    }
    Ok(v)
}
impl Op {
    /// Number of bus bytes, including one pad byte in every word.
    pub const fn size(self) -> usize {
        match self {
            Self::Full(..) => 12,
            Self::End => 4,
            _ => 8,
        }
    }
    /// Decode the first complete instruction in a bus-order byte slice.
    pub fn decode(src: &[u8]) -> Result<Self> {
        let a = word(src, 0)?;
        let code = a >> 16;
        if code == 255 {
            return if a == 0x00ff_ffff {
                Ok(Self::End)
            } else {
                Err(BAD)
            };
        }
        let b = word(src, 1)?;
        let address = (a & 0xffff) << 8 | b >> 16;
        match code {
            0 => Ok(Self::Full(
                a << 16 | b >> 8,
                (b & 255) << 24 | word(src, 2)?,
            )),
            2 => Ok(Self::Short((a >> 8) as u8, (a & 255) << 24 | b)),
            4 => Ok(Self::Low(address, b as u16)),
            5 => Ok(Self::High(address, b as u16)),
            _ => Err(BAD),
        }
    }
    /// Encode an instruction atomically. Errors leave the destination intact.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let used = self.size();
        let out = dst.get_mut(..used).ok_or(SPACE)?;
        let words = match self {
            Self::Full(reg, data) => [
                reg >> 16,
                (reg & 0xffff) << 8 | data >> 24,
                data & 0x00ff_ffff,
            ],
            Self::Short(index, data) => [
                0x0002_0000 | u32::from(index) << 8 | data >> 24,
                data & 0x00ff_ffff,
                0,
            ],
            Self::Low(addr, data) | Self::High(addr, data) => {
                if addr > 0x00ff_ffff {
                    return Err(BAD);
                }
                let op = if matches!(self, Self::Low(..)) { 4 } else { 5 };
                [
                    op << 16 | addr >> 8,
                    (addr & 255) << 16 | u32::from(data),
                    0,
                ]
            }
            Self::End => [0x00ff_ffff, 0, 0],
        };
        for (dst, value) in out.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            dst.copy_from_slice(&value.to_be_bytes());
        }
        Ok(used)
    }
    fn matches(self, rhs: Self) -> bool {
        match (self, rhs) {
            (Self::Full(a, _), Self::Full(b, _))
            | (Self::Low(a, _), Self::Low(b, _))
            | (Self::High(a, _), Self::High(b, _)) => a == b,
            (Self::Short(a, _), Self::Short(b, _)) => a == b,
            _ => false,
        }
    }
}
/// Checked in-place editor. Bytes beyond the terminator are free space.
pub struct Sequence<'a> {
    data: &'a mut [u8],
    end: usize,
}
impl<'a> Sequence<'a> {
    /// Parse a complete existing list before it can be modified.
    pub fn parse(data: &'a mut [u8]) -> Result<Self> {
        if !data.len().is_multiple_of(4) {
            return Err(BAD);
        }
        let mut end = 0;
        loop {
            let op = Op::decode(&data[end..])?;
            if op == Op::End {
                return Ok(Self { data, end });
            }
            end += op.size();
        }
    }
    /// Edited prefix, including the new terminator.
    pub fn bytes(&self) -> &[u8] {
        &self.data[..self.end + 4]
    }
    /// Replace a matching instruction when requested. Append otherwise.
    /// Use append for key sequences whose write order matters.
    pub fn put(&mut self, op: Op, replace: bool) -> Result<()> {
        if op == Op::End {
            return Err(BAD);
        }
        let mut pos = 0;
        if replace {
            while pos < self.end {
                let prior = Op::decode(&self.data[pos..])?;
                if prior.matches(op) {
                    op.encode(&mut self.data[pos..])?;
                    return Ok(());
                }
                pos += prior.size();
            }
        }
        if self.data.len() - self.end < op.size() + 4 {
            return Err(SPACE);
        }
        let used = op.encode(&mut self.data[self.end..])?;
        self.end += used;
        Op::End.encode(&mut self.data[self.end..])?;
        Ok(())
    }
    pub(crate) fn low(&mut self, reg: Register, value: u32) -> Result<()> {
        self.put(Op::Low(reg.offset as u32, value as u16), true)
    }
    pub(crate) fn high(&mut self, reg: Register, value: u32) -> Result<()> {
        self.put(Op::High(reg.offset as u32, (value >> 16) as u16), true)
    }
    pub(crate) fn full(&mut self, reg: Register, value: u32) -> Result<()> {
        self.put(Op::Full(reg.offset as u32, value), true)
    }
}
