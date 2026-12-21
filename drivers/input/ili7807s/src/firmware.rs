//! Binary ILI images. The AF block table has 24-bit big-endian inclusive
//! extents. B0 records override destinations by one-based block number.
use crate::{Coordinates, Error, Invalid, Result, Unsupported};

/// Non-reflected controller CRC, initial value all ones, no final XOR.
pub const fn crc32(data: &[u8]) -> u32 {
    hw::crc32::be(u32::MAX, data)
}

const BAD: Error = Error::Invalid(Invalid::Image);
fn be24(b: &[u8]) -> u32 {
    u32::from_be_bytes([0, b[0], b[1], b[2]])
}
fn be32(b: &[u8]) -> u32 {
    u32::from_be_bytes([b[0], b[1], b[2], b[3]])
}

/// Firmware's report information block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Firmware version.
    pub version: u32,
    /// Firmware core.
    pub core: u32,
    /// Report coordinate system.
    pub coordinates: Coordinates,
}

/// One of the three application blocks.
#[derive(Clone, Copy, Debug)]
pub struct Block<'a> {
    /// IRAM destination.
    pub address: u32,
    /// Data including the big-endian CRC.
    pub bytes: &'a [u8],
    /// Validated CRC.
    pub crc: u32,
}

/// A checked ILI image. MP test code is checked and never executed.
#[derive(Debug)]
pub struct Firmware<'a> {
    blocks: [Block<'a>; 3],
    info: Info,
}
impl<'a> Firmware<'a> {
    /// Validate all blocks before entering ICE mode. Supports firmware
    /// with built-in wake gestures and AP, data and tuning sections.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        if !(257..0x4_0000).contains(&data.len()) {
            return Err(BAD);
        }
        let (h, payload) = data.split_at(256);
        if h[22..26] == [0xff; 4] {
            return Err(BAD);
        }
        let mask = u16::from_be_bytes([h[129], h[130]]);
        if mask.count_ones() != u32::from(h[131]) || mask & 7 != 7 {
            return Err(BAD);
        }
        if mask & !0x17 != 0 {
            return Err(Error::Unsupported(Unsupported::Version));
        }
        let mut dest = [None; 16];
        for entry in h[4..68].as_chunks::<4>().0 {
            let addr = be24(entry);
            if addr == 0 || entry[3] == 0 {
                continue;
            }
            let slot = dest.get_mut(usize::from(entry[3] - 1)).ok_or(BAD)?;
            if slot.replace(addr).is_some() {
                return Err(BAD);
            }
        }
        let mut blocks = [Block {
            address: 0,
            bytes: &[][..],
            crc: 0,
        }; 3];
        let mut extents = [(0, 0); 16];
        for (i, dst) in dest.iter().enumerate() {
            if mask & (1 << i) == 0 {
                continue;
            }
            let r = &h[132 + i * 6..];
            let start = be24(r) as usize;
            let end = be24(&r[3..]) as usize;
            if extents[..i].iter().any(|&(lo, hi)| start < hi && lo <= end) {
                return Err(BAD);
            }
            extents[i] = (start, end + 1);
            let bytes = payload
                .get(start..=end)
                .filter(|b| b.len() > 4)
                .ok_or(BAD)?;
            let (content, tail) = bytes.split_at(bytes.len() - 4);
            let crc = be32(tail);
            if crc32(content) != crc {
                return Err(BAD);
            }
            if i >= 3 {
                continue;
            }
            let address = dst.unwrap_or(match i {
                0 => 0,
                1 => 0x20610,
                _ => blocks[1].address + blocks[1].bytes.len() as u32,
            });
            let limit = address + (bytes.len() as u32).next_multiple_of(4);
            if content.len() > 0x1_ffff
                || address & 3 != 0
                || limit > 0x3_0000
                || blocks[..i].iter().any(|b| {
                    address < b.address + (b.bytes.len() as u32).next_multiple_of(4)
                        && b.address < limit
                })
            {
                return Err(BAD);
            }
            blocks[i] = Block {
                address,
                bytes,
                crc,
            };
        }
        let ap = blocks[0].bytes;
        let info = ap.last_chunk::<80>().ok_or(BAD)?;
        let core = be32(&info[68..]);
        let coordinates = if core >= 0x0104_0300 && info[0] & 1 != 0 {
            Coordinates::Pixels
        } else {
            Coordinates::Raw
        };
        Ok(Self {
            blocks,
            info: Info {
                version: be32(&info[48..]),
                core,
                coordinates,
            },
        })
    }

    /// Application image, data and tuning in download order.
    pub const fn blocks(&self) -> &[Block<'a>; 3] {
        &self.blocks
    }
    /// Version and coordinate mode.
    pub const fn info(&self) -> Info {
        self.info
    }
}
