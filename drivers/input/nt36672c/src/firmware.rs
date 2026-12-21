//! Novatek no-flash image. All offsets are little endian and the
//! bootloader encodes lengths as the last index, with zero reserved.
//! linux: nvt_get_fw_need_write_size, nvt_bin_header_parser, CheckSum.
use crate::{Error, Invalid, Result};

const BAD: Error = Error::Invalid(Invalid::Image);
const SECTOR: usize = 4096;
const INFO: usize = 0x30;
const SRAM_END: usize = 0x3_0000;

fn word(b: &[u8], offset: usize) -> Result<u32> {
    let s = b
        .get(offset..)
        .and_then(|v| v.first_chunk::<4>())
        .ok_or(BAD)?;
    Ok(u32::from_le_bytes(*s))
}

/// One nonempty, prevalidated SRAM transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Partition<'a> {
    /// SRAM start.
    pub address: u32,
    /// Exact bytes including the last encoded index.
    pub bytes: &'a [u8],
    /// Hardware CRC from the header.
    pub crc: u32,
}

/// Validated, borrowed image. No allocation per header entry.
#[derive(Clone, Copy, Debug)]
pub struct Firmware<'a> {
    image: &'a [u8],
    info: usize,
    overlays: usize,
    version: u8,
}
impl<'a> Firmware<'a> {
    /// Check footer, version pair, partition tables, every transfer extent
    /// and the two 17-bit CRC lengths before bootloader reset.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        if !(SECTOR..=0x80_0000).contains(&data.len()) {
            return Err(BAD);
        }
        let (image, tail) = data.split_at(data.len() - 4);
        let sum = image
            .iter()
            .fold(image.len() as u32 - 1, |s, &b| s.wrapping_add(u32::from(b)));
        if sum.wrapping_neg() != word(tail, 0)? {
            return Err(BAD);
        }
        let sector = image
            .as_chunks::<SECTOR>()
            .0
            .iter()
            .rev()
            .find(|s| s.ends_with(b"NVT") || s.ends_with(b"MOD"))
            .ok_or(BAD)?;
        if sector[0] != !sector[1] {
            return Err(BAD);
        }
        let end = word(image, 0)? as usize;
        if !(INFO..=SECTOR).contains(&end) || !end.is_multiple_of(16) {
            return Err(BAD);
        }
        let count = image[0x28];
        let overlays = if count & 16 == 0 {
            0
        } else {
            usize::from(count & 15)
        };
        let fw = Self {
            image,
            info: (end - INFO) / 16,
            overlays,
            version: sector[0],
        };
        for i in 0..fw.count() {
            let p = fw.partition(i)?;
            if i < 2 {
                let bank = p.ok_or(BAD)?;
                let len = bank.bytes.len();
                if hw::crc32::be(u32::MAX, bank.bytes) != bank.crc {
                    return Err(BAD);
                }
                if len > 0x2_0000 || (i == 1 && len < overlays * 16) {
                    return Err(BAD);
                }
            }
        }
        Ok(fw)
    }

    /// Version byte from the sector with the end marker.
    pub const fn version(&self) -> u8 {
        self.version
    }

    pub(crate) const fn count(&self) -> usize {
        2 + self.info + self.overlays
    }

    pub(crate) fn partition(&self, i: usize) -> Result<Option<Partition<'a>>> {
        let b = self.image;
        let (offset, address, size, crc) = if i < 2 {
            let p = 12 * i;
            (
                word(b, p)?,
                word(b, p + 4)?,
                word(b, p + 8)?,
                word(b, 24 + 4 * i)?,
            )
        } else {
            if i >= self.count() {
                return Err(BAD);
            }
            let p = if i < 2 + self.info {
                INFO + 16 * (i - 2)
            } else {
                (word(b, 12)? as usize)
                    .checked_add(16 * (i - 2 - self.info))
                    .ok_or(BAD)?
            };
            let h = b.get(p..).ok_or(BAD)?;
            (word(h, 8)?, word(h, 0)?, word(h, 4)?, word(h, 12)?)
        };
        if size == 0 {
            return Ok(None);
        }
        let len = (size as usize).checked_add(1).ok_or(BAD)?;
        if (address as usize).checked_add(len).ok_or(BAD)? > SRAM_END {
            return Err(BAD);
        }
        let bytes = b
            .get(offset as usize..)
            .and_then(|s| s.get(..len))
            .ok_or(BAD)?;
        Ok(Some(Partition {
            address,
            bytes,
            crc,
        }))
    }

    /// Iterate only the nonempty partitions, in download order.
    pub fn partitions(&self) -> impl Iterator<Item = Partition<'a>> + '_ {
        (0..self.count()).filter_map(|i| self.partition(i).ok().flatten())
    }
}
