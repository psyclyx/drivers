//! CSI-2 header layout before lane distribution.
use super::Error;
use crate::{Lanes, PacketId, Phy};
use mipi::{crc, ecc26 as ecc, repair26};

impl Lanes {
    /// Packet header bytes, including both sets of C-PHY copies.
    #[must_use]
    pub const fn header_bytes(self) -> usize {
        match self.phy() {
            Phy::Dphy => 4,
            Phy::Cphy => self.count() as usize * 12,
        }
    }

    /// Total logical bytes, including any footer and C-PHY filler.
    /// Pass `None` for a short packet and `Some(wc)` for a long packet.
    /// SoT, Sync Word, EoT and other PHY signaling are separate.
    #[must_use]
    pub const fn packet_bytes(self, word_count: Option<u16>) -> usize {
        let header = self.header_bytes();
        let Some(wc) = word_count else {
            return header;
        };
        let size = wc as usize + 2;
        match self.phy() {
            Phy::Dphy => header + size,
            Phy::Cphy => {
                let stripe = 2 * self.count() as usize;
                header + size.div_ceil(stripe) * stripe
            }
        }
    }
}

/// Correctable damage observed when decoding a header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Repair {
    /// The header passed all checks.
    None,
    /// Corrected bit index in a little-endian 32-bit D-PHY header.
    Dphy {
        /// Zero is the low bit of the Data Type.
        bit: u8,
    },
    /// Discarded bad copies of a C-PHY header.
    Cphy {
        /// Bit i for trio i in the first set, bit N+i in the second.
        discarded: u8,
    },
}

/// Short packet data or long packet word count, in host order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Combined virtual channel and data type.
    pub id: PacketId,
    /// Short packet field or payload byte count.
    pub value: u16,
}
impl Header {
    /// A short packet carries a value in the header alone.
    /// A long packet carries a byte count and always has a footer.
    #[must_use]
    pub const fn new(id: PacketId, value: u16) -> Self {
        Self { id, value }
    }

    /// Payload length, or no value for a short packet.
    #[must_use]
    pub const fn word_count(self) -> Option<u16> {
        if self.id.dt().short() {
            None
        } else {
            Some(self.value)
        }
    }
    /// Exact serialized size of the packet.
    #[must_use]
    pub const fn packet_bytes(self, lanes: Lanes) -> usize {
        lanes.packet_bytes(self.word_count())
    }
    pub(crate) fn validate(self, lanes: Lanes) -> Result<(), Error> {
        if lanes.phy() == Phy::Dphy && self.id.vc() >= 16 {
            return Err(Error::Channel(self.id.vc()));
        }
        Ok(())
    }

    /// Build the D-PHY header with extended virtual channel bits.
    pub fn dphy(self) -> Result<[u8; 4], Error> {
        if self.id.vc() >= 16 {
            return Err(Error::Channel(self.id.vc()));
        }
        let raw = u32::from(self.id.di())
            | (u32::from(self.value) << 8)
            | (u32::from(self.id.extension()) << 30);
        Ok((raw | (u32::from(ecc(raw)) << 24)).to_le_bytes())
    }
    fn from_dphy(bytes: &[u8]) -> Result<(Self, Repair), Error> {
        let raw = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        let (fixed, corrected) = repair26(raw).map_err(Error::Ecc)?;
        let repair = corrected.map_or(Repair::None, |bit| Repair::Dphy { bit });
        let channel = (fixed >> 30) as u8;
        let id = PacketId::decode(fixed as u8, channel).ok_or(Error::Channel(channel))?;
        Ok((Self::new(id, (fixed >> 8) as u16), repair))
    }

    /// One C-PHY copy before replication or PHY sync insertion.
    #[must_use]
    pub fn cphy(self) -> [u8; 6] {
        let [lo, hi] = self.value.to_le_bytes();
        let mut data = [self.id.extension(), self.id.di(), lo, hi, 0, 0];
        let checksum = crc(&data[..4]);
        data[4..].copy_from_slice(&checksum.to_le_bytes());
        data
    }
    fn from_cphy(n: usize, bytes: &[u8]) -> Result<(Self, Repair), Error> {
        let mut agreed = None;
        let mut discarded = 0;
        for half in 0..2 {
            for lane in 0..n {
                let base = half * 6 * n + lane * 2;
                let word = |i: usize| {
                    let p = base + i * 2 * n;
                    [bytes[p], bytes[p + 1]]
                };
                let [high, di] = word(0);
                let [lo, hi] = word(1);
                if high > 7 || crc(&[high, di, lo, hi]) != u16::from_le_bytes(word(2)) {
                    discarded |= 1 << (half * n + lane);
                    continue;
                }
                let id = PacketId::decode(di, high).ok_or(Error::Channel(high))?;
                let sample = Self::new(id, u16::from_le_bytes([lo, hi]));
                if agreed.is_some_and(|other| other != sample) {
                    return Err(Error::Conflict);
                }
                agreed = Some(sample);
            }
        }
        let header = agreed.ok_or(Error::HeaderCrc)?;
        let repair = if discarded == 0 {
            Repair::None
        } else {
            Repair::Cphy { discarded }
        };
        Ok((header, repair))
    }

    /// Serialize just the header. Each 16-bit C-PHY word is repeated
    /// once per active trio. A second identical half follows the first.
    #[inline]
    pub fn write(self, lanes: Lanes, dst: &mut [u8]) -> Result<usize, Error> {
        let size = lanes.header_bytes();
        let head = dst.get_mut(..size).ok_or(Error::Length)?;
        match lanes.phy() {
            Phy::Dphy => head.copy_from_slice(&self.dphy()?),
            Phy::Cphy => {
                let copy = self.cphy();
                let stripe = usize::from(lanes.count()) * 2;
                for half in head.chunks_exact_mut(size / 2) {
                    for (src, group) in copy
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .zip(half.chunks_exact_mut(stripe))
                    {
                        group.as_chunks_mut::<2>().0.fill(*src);
                    }
                }
            }
        }
        Ok(size)
    }

    /// Validate and recover a header at the start of a byte span.
    /// A single D-PHY bit can be corrected. A C-PHY receiver needs
    /// at least one valid copy, with no conflicting valid copies.
    #[inline]
    pub fn read(lanes: Lanes, bytes: &[u8]) -> Result<(Self, Repair), Error> {
        let head = bytes.get(..lanes.header_bytes()).ok_or(Error::Length)?;
        match lanes.phy() {
            Phy::Dphy => Self::from_dphy(head),
            Phy::Cphy => Self::from_cphy(usize::from(lanes.count()), head),
        }
    }
}
