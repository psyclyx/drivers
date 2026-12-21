//! Hardware counter initialization and snapshots. linux:
//! ipahal_hw_stats_i.h and ipahal_generate_init_pyld_tethering.
use crate::{Error, Result};
use hw::ByteSource;
/// Number of endpoint bits per mask.
pub const ENDPOINTS: usize = 32;
/// Size of one dual-stack counter.
pub const BYTES: usize = 24;
/// Offset of a selected channel within a packed mask.
pub const fn index(mask: u32, endpoint: u8) -> Option<usize> {
    if endpoint >= 32 || mask & (1 << endpoint) == 0 {
        return None;
    }
    Some((mask & ((1 << endpoint) - 1)).count_ones() as usize)
}
/// Per-endpoint quota or tethering pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Traffic {
    /// IPv4 bytes.
    pub ipv4_bytes: u64,
    /// IPv4 packets.
    pub ipv4_packets: u32,
    /// IPv6 bytes.
    pub ipv6_bytes: u64,
    /// IPv6 packets.
    pub ipv6_packets: u32,
}

fn check(src: &(impl ByteSource + ?Sized), offset: usize, len: usize) -> Result<()> {
    if offset > src.len() || len > src.len() - offset {
        return Err(Error::Length);
    }
    Ok(())
}
impl Traffic {
    /// Read a dual-stack record in a synchronized counter snapshot.
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        check(src, at, BYTES)?;
        Ok(Self {
            ipv4_bytes: src.u64_at(at),
            ipv4_packets: src.u32_at(at + 8),
            ipv6_packets: src.u32_at(at + 12),
            ipv6_bytes: src.u64_at(at + 16),
        })
    }
    /// Look up a selected pipe by physical endpoint ID.
    pub fn quota(src: &(impl ByteSource + ?Sized), mask: u32, endpoint: u8) -> Result<Self> {
        Self::read(src, index(mask, endpoint).ok_or(Error::Range)? * BYTES)
    }
}
/// Per-endpoint drop counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Drops {
    /// 40-bit byte count.
    pub bytes: u64,
    /// 24-bit packet count.
    pub packets: u32,
}

impl Drops {
    /// Decode one packed drop record.
    pub fn read(src: &(impl ByteSource + ?Sized), mask: u32, endpoint: u8) -> Result<Self> {
        let at = index(mask, endpoint).ok_or(Error::Range)? * 8;
        check(src, at, 8)?;
        let v = src.u64_at(at);
        Ok(Self {
            bytes: v & ((1 << 40) - 1),
            packets: (v >> 40) as u32,
        })
    }
}
/// Filter and route counters on IPA 4.5 and later.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter {
    /// Hashable packets.
    pub hash: u32,
    /// Total packets.
    pub packets: u32,
    /// Total bytes.
    pub bytes: u64,
}

impl Counter {
    /// Counters are addressed starting at one. Zero disables accounting.
    pub const fn offset(id: u8) -> Option<usize> {
        if id == 0 {
            None
        } else {
            Some((id as usize - 1) * 16)
        }
    }
    /// Read one rule counter.
    pub fn read(src: &(impl ByteSource + ?Sized), id: u8) -> Result<Self> {
        let at = Self::offset(id).ok_or(Error::Range)?;
        check(src, at, 16)?;
        Ok(Self {
            hash: src.u32_at(at),
            packets: src.u32_at(at + 4),
            bytes: src.u64_at(at + 8),
        })
    }
    /// Initial payload for one counter.
    pub fn encode(self) -> [u8; 16] {
        let mut out = [0; 16];
        out[..4].copy_from_slice(&self.hash.to_le_bytes());
        out[4..8].copy_from_slice(&self.packets.to_le_bytes());
        out[8..].copy_from_slice(&self.bytes.to_le_bytes());
        out
    }
}
/// Compact producer/destination matrix. Each selected producer has one
/// eight-byte header, then the data area stores one record per set pair.
#[derive(Clone, Copy, Debug)]
pub struct Tethering<'a> {
    destinations: &'a [u32; ENDPOINTS],
    sources: u32,
    size: usize,
}
impl<'a> Tethering<'a> {
    /// Select producers with at least one destination.
    pub fn new(destinations: &'a [u32; ENDPOINTS]) -> Self {
        let mut sources = 0;
        let mut size = 0;
        for (i, &mask) in destinations.iter().enumerate() {
            if mask != 0 {
                sources |= 1 << i;
                size += 8 + mask.count_ones() as usize * BYTES;
            }
        }
        Self {
            destinations,
            sources,
            size,
        }
    }
    /// Producer mask for the selector register.
    pub const fn sources(self) -> u32 {
        self.sources
    }
    /// Combined header and record length.
    pub const fn bytes(self) -> usize {
        self.size
    }
    fn start(self) -> usize {
        self.sources.count_ones() as usize * 8
    }
    /// Zero counters and encode header offsets in units of eight bytes.
    pub fn initialize(self, dst: &mut [u8]) -> Result<()> {
        let data = dst.get_mut(..self.size).ok_or(Error::Capacity)?;
        data.fill(0);
        let mut offset = self.start() / 8;
        for (hdr, &mask) in data[..self.start()]
            .as_chunks_mut::<8>()
            .0
            .iter_mut()
            .zip(self.destinations.iter().filter(|&&m| m != 0))
        {
            hdr[..4].copy_from_slice(&mask.to_le_bytes());
            hdr[4..].copy_from_slice(&(offset as u32).to_le_bytes());
            offset += mask.count_ones() as usize * 3;
        }
        Ok(())
    }
    /// Locate a pair in a complete counter image without trusting firmware offsets.
    pub fn offset(self, source: u8, destination: u8) -> Option<usize> {
        let i = usize::from(source);
        let local = index(*self.destinations.get(i)?, destination)?;
        let prior: usize = self.destinations[..i]
            .iter()
            .map(|m| m.count_ones() as usize)
            .sum();
        Some(self.start() + (prior + local) * BYTES)
    }
    /// Read one pair from a synchronized image.
    pub fn read(
        self,
        src: &(impl ByteSource + ?Sized),
        source: u8,
        destination: u8,
    ) -> Result<Traffic> {
        Traffic::read(src, self.offset(source, destination).ok_or(Error::Range)?)
    }
}
