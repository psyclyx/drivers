//! NAT and IPv6 connection-tracking table entries.
//! Addresses and ports are numeric host values, serialized least
//! significant byte first. linux: ipahal_nat_i.h.
use crate::{
    Error, Result,
    command::{Bank, Lookup},
};
use hw::ByteSource;
/// Translation record control and last-use fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flow {
    /// Divert to the exception path.
    pub redirect: bool,
    /// Entry active.
    pub enabled: bool,
    /// 24-bit last-use timestamp.
    pub time: u32,
    /// Transport protocol.
    pub protocol: u8,
}

impl Flow {
    /// Hardware ownership and timestamp bits. Word zero leaves bits 0..29 clear.
    pub const fn word(self) -> Option<u64> {
        if self.time >= 1 << 24 {
            return None;
        }
        Some(
            ((self.redirect as u64) << 30)
                | ((self.enabled as u64) << 31)
                | ((self.time as u64) << 32)
                | ((self.protocol as u64) << 56),
        )
    }
    /// Extract ownership, timestamp and protocol, ignoring checksum bits.
    pub const fn read(word: u64) -> Self {
        Self {
            redirect: word & (1 << 30) != 0,
            enabled: word & (1 << 31) != 0,
            time: ((word >> 32) & 0xff_ffff) as u32,
            protocol: (word >> 56) as u8,
        }
    }
}
/// IPv4 NAT entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ipv4 {
    /// Private IPv4 address.
    pub private: u32,
    /// Remote IPv4 address.
    pub target: u32,
    /// Next collision.
    pub next: u16,
    /// Public transport port.
    pub public_port: u16,
    /// Private transport port.
    pub private_port: u16,
    /// Remote transport port.
    pub target_port: u16,
    /// IP checksum delta.
    pub ip_checksum: u16,
    /// Protocol, timestamp and flags.
    pub flow: Flow,
    /// Previous collision.
    pub previous: u16,
    /// Index-table slot.
    pub index: u16,
    /// Packet data network selector.
    pub pdn: u8,
    /// TCP or UDP checksum delta.
    pub transport_checksum: u16,
}

impl Ipv4 {
    /// Serialize one complete NAT entry.
    pub fn encode(self) -> Result<[u8; 32]> {
        if self.pdn >= 16 {
            return Err(Error::Range);
        }
        let mut out = [0; 32];
        out[..4].copy_from_slice(&self.private.to_le_bytes());
        out[4..8].copy_from_slice(&self.target.to_le_bytes());
        for (chunk, v) in out[8..16].as_chunks_mut::<2>().0.iter_mut().zip([
            self.next,
            self.public_port,
            self.private_port,
            self.target_port,
        ]) {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        let control = self.flow.word().ok_or(Error::Range)? | u64::from(self.ip_checksum);
        out[16..24].copy_from_slice(&control.to_le_bytes());
        out[24..26].copy_from_slice(&self.previous.to_le_bytes());
        out[26..28].copy_from_slice(&self.index.to_le_bytes());
        out[29] = self.pdn << 4;
        out[30..].copy_from_slice(&self.transport_checksum.to_le_bytes());
        Ok(out)
    }
    /// Decode one synchronized record.
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        check(src, at, 32)?;
        Ok(Self {
            private: src.u32_at(at),
            target: src.u32_at(at + 4),
            next: src.u16_at(at + 8),
            public_port: src.u16_at(at + 10),
            private_port: src.u16_at(at + 12),
            target_port: src.u16_at(at + 14),
            ip_checksum: src.u16_at(at + 16),
            flow: Flow::read(src.u64_at(at + 16)),
            previous: src.u16_at(at + 24),
            index: src.u16_at(at + 26),
            pdn: src.u8_at(at + 29) >> 4,
            transport_checksum: src.u16_at(at + 30),
        })
    }
}
/// Reverse lookup entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Index {
    /// NAT record index.
    pub entry: u16,
    /// Collision link.
    pub next: u16,
}

impl Index {
    /// Device image.
    pub const fn encode(self) -> [u8; 4] {
        ((self.entry as u32) | ((self.next as u32) << 16)).to_le_bytes()
    }
    /// Decode a reverse index slot.
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        check(src, at, 4)?;
        Ok(Self {
            entry: src.u16_at(at),
            next: src.u16_at(at + 2),
        })
    }
}
/// Packet data network public address configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pdn {
    /// Public IPv4 address.
    pub address: u32,
    /// Source metadata.
    pub source: u32,
    /// Destination metadata.
    pub destination: u32,
}

impl Pdn {
    /// Device image with reserved word cleared.
    pub fn encode(self) -> [u8; 16] {
        let mut out = [0; 16];
        for (chunk, v) in
            out.as_chunks_mut::<4>()
                .0
                .iter_mut()
                .zip([self.address, self.source, self.destination])
        {
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        out
    }
    /// Decode one PDN slot.
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        check(src, at, 16)?;
        Ok(Self {
            address: src.u32_at(at),
            source: src.u32_at(at + 4),
            destination: src.u32_at(at + 8),
        })
    }
}
/// IPv6 connection-tracking entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ipv6 {
    /// Source IPv6 address.
    pub source: u128,
    /// Destination IPv6 address.
    pub destination: u128,
    /// Protocol, timestamp and flags.
    pub flow: Flow,
    /// Collision link.
    pub next: u16,
    /// Destination transport port.
    pub destination_port: u16,
    /// Source transport port.
    pub source_port: u16,
    /// Outbound direction allowed.
    pub outbound: bool,
    /// Inbound direction allowed.
    pub inbound: bool,
    /// Previous collision.
    pub previous: u16,
}

impl Ipv6 {
    /// Serialize addresses low word first.
    pub fn encode(self) -> Result<[u8; 64]> {
        let mut out = [0; 64];
        out[..16].copy_from_slice(&self.source.to_le_bytes());
        out[16..32].copy_from_slice(&self.destination.to_le_bytes());
        out[32..40].copy_from_slice(&self.flow.word().ok_or(Error::Range)?.to_le_bytes());
        out[40..42].copy_from_slice(&self.next.to_le_bytes());
        out[42..44].copy_from_slice(&self.destination_port.to_le_bytes());
        out[44..46].copy_from_slice(&self.source_port.to_le_bytes());
        out[46] = (u8::from(self.outbound) << 6) | (u8::from(self.inbound) << 7);
        out[54..56].copy_from_slice(&self.previous.to_le_bytes());
        Ok(out)
    }
    /// Decode one synchronized connection record.
    pub fn read(src: &(impl ByteSource + ?Sized), at: usize) -> Result<Self> {
        check(src, at, 64)?;
        Ok(Self {
            source: u128::from_le_bytes(src.array_at(at)),
            destination: u128::from_le_bytes(src.array_at(at + 16)),
            flow: Flow::read(src.u64_at(at + 32)),
            next: src.u16_at(at + 40),
            destination_port: src.u16_at(at + 42),
            source_port: src.u16_at(at + 44),
            outbound: src.u8_at(at + 46) & 64 != 0,
            inbound: src.u8_at(at + 46) & 128 != 0,
            previous: src.u16_at(at + 54),
        })
    }
}
fn check(src: &(impl ByteSource + ?Sized), at: usize, n: usize) -> Result<()> {
    if at > src.len() || n > src.len() - at {
        return Err(Error::Length);
    }
    Ok(())
}
/// Required table bytes including the reserved base entry.
pub const fn size(rules: Lookup, bank: Bank) -> u32 {
    let entries = match bank {
        Bank::NatExtra | Bank::IndexExtra | Bank::TrackExtra => rules.collisions as u32,
        _ => rules.entries as u32 + 1,
    };
    entries * bank.stride()
}
