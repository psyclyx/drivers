//! Fixed-ring and posted-buffer downlink formats.
use super::MASK36;
use crate::{Error, Result};
use hw::ByteSource;

/// Downlink descriptor mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RxFormat {
    /// Modem manages the shared data ring.
    Ring = 0,
    /// AP posts individual receive slots.
    Socket = 1,
}
impl RxFormat {
    /// Descriptor stride in bytes.
    pub const fn stride(self) -> usize {
        match self {
            Self::Ring => 24,
            Self::Socket => 16,
        }
    }
}
hw::flags! {
    /// Receive status.
    pub struct Status(u8){
        /// Descriptor completed.
        DONE=0,"PKTPROC_STATUS_DONE";
        /// Transport checksum failed.
        TCPCF=2,"PKTPROC_STATUS_TCPCF";
        /// IP checksum failed.
        IPCSF=3,"PKTPROC_STATUS_IPCSF";
        /// Ignore hardware checksum.
        IGNR=4,"PKTPROC_STATUS_IGNR";
        /// Transport checksum checked.
        TCPC=5,"PKTPROC_STATUS_TCPC";
        /// IP checksum checked.
        IPCS=6,"PKTPROC_STATUS_IPCS";
        /// Packet filter indication.
        PFD=7,"PKTPROC_STATUS_PFD";
    }
}
impl Status {
    /// Linux pktproc_check_hw_checksum requires both checks and no
    /// failure or ignore flags.
    pub const fn checksum_ok(self) -> bool {
        self.contains(Self::TCPC.with(Self::IPCS))
            && !self.intersects(Self::TCPCF.with(Self::IPCSF).with(Self::IGNR))
    }
}
hw::flags! {
    /// Receive coalescing state.
    pub struct Lro(u8){
        /// Final payload segment.
        LAST=0,"LRO_LAST_SEG";
        /// Intermediate payload segment.
        MIDDLE=1,"LRO_MID_SEG";
        /// First segment with transport headers.
        FIRST=2,"LRO_FIRST_SEG";
        /// Packet flag.
        PACKET=3,"LRO_PACKET";
        /// Offload enabled.
        ON=4,"LRO_MODE_ON";
    }
}
hw::bitfield! {
    /// First eight bytes of a posted socket descriptor.
    pub struct Metadata(u64){
        /// Byte address.
        ADDRESS:[0..36],
        /// HEAD and RINGEND.
        CONTROL:[40..48],
        /// Completion and checksums.
        STATUS:[48..56],
        /// Coalescing.
        LRO:[56..61],
        /// Address translation indication.
        CLAT:[61..63],
    }
}
/// Common downlink information.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Rx {
    /// Modem address in bytes.
    pub address: u64,
    /// Length excluding any front padding.
    pub length: u16,
    /// Raw IP bearer channel.
    pub channel: u8,
    /// Checksum and completion flags.
    pub status: Status,
    /// Filter result.
    pub filter: u16,
    /// Per-packet metadata, 16 bits in socket mode.
    pub information: u32,
    /// Socket-mode queue position flags.
    pub control: u8,
    /// Coalescing flags.
    pub lro: Lro,
    /// Address translation flags.
    pub clat: u8,
    /// Socket-mode integration field.
    pub itg: u8,
}
impl Rx {
    /// Create a clean socket buffer offer at the given position.
    pub fn offer(address: u64, index: u32, count: u32) -> Result<[u8; 16]> {
        if index >= count || count < 2 || address > MASK36 {
            return Err(Error::Field);
        }
        let mut bytes = [0; 16];
        bytes[..8].copy_from_slice(&address.to_le_bytes());
        bytes[5] = if index == 0 {
            0x80
        } else if index == count - 1 {
            0x08
        } else {
            0
        };
        Ok(bytes)
    }
    /// Parse a descriptor. Validate the channel, length, address and
    /// ownership against the queue before touching any payload.
    pub fn parse<B: ByteSource + ?Sized>(mode: RxFormat, b: &B) -> Result<Self> {
        if b.len() < mode.stride() {
            return Err(Error::Short);
        }
        Ok(match mode {
            RxFormat::Ring => Self {
                address: u64::from(b.u32_at(0)),
                information: b.u32_at(4),
                filter: b.u16_at(14),
                length: b.u16_at(16),
                channel: b.u8_at(18),
                status: Status(b.u8_at(20)),
                ..Self::default()
            },
            RxFormat::Socket => {
                let meta = Metadata(b.u64_at(0));
                if meta.0 & (15 << 36) != 0 {
                    return Err(Error::Field);
                }
                Self {
                    address: meta.get(Metadata::ADDRESS),
                    control: meta.get(Metadata::CONTROL) as u8,
                    status: Status(meta.get(Metadata::STATUS) as u8),
                    lro: Lro(meta.get(Metadata::LRO) as u8),
                    clat: meta.get(Metadata::CLAT) as u8,
                    length: b.u16_at(8),
                    filter: b.u16_at(10),
                    information: u32::from(b.u16_at(12)),
                    channel: b.u8_at(14),
                    itg: (b.u8_at(15) >> 4) & 3,
                }
            }
        })
    }
    /// Emit a completed descriptor. Reject metadata the selected
    /// format cannot represent and clear all reserved bits.
    pub fn write(self, mode: RxFormat, dst: &mut [u8]) -> Result<usize> {
        let b = dst.get_mut(..mode.stride()).ok_or(Error::Short)?;
        match mode {
            RxFormat::Ring => {
                if self.address > u64::from(u32::MAX)
                    || !self.lro.is_empty()
                    || self.control | self.clat | self.itg != 0
                {
                    return Err(Error::Field);
                }
                b.fill(0);
                b[..4].copy_from_slice(&(self.address as u32).to_le_bytes());
                b[4..8].copy_from_slice(&self.information.to_le_bytes());
                b[14..16].copy_from_slice(&self.filter.to_le_bytes());
                b[16..18].copy_from_slice(&self.length.to_le_bytes());
                b[18] = self.channel;
                b[20] = self.status.0;
            }
            RxFormat::Socket => {
                if self.address > MASK36
                    || self.lro.0 > 31
                    || self.clat > 3
                    || self.itg > 3
                    || self.information > u32::from(u16::MAX)
                {
                    return Err(Error::Field);
                }
                let meta = Metadata(self.address)
                    .with(Metadata::CONTROL, u64::from(self.control))
                    .with(Metadata::STATUS, u64::from(self.status.0))
                    .with(Metadata::LRO, u64::from(self.lro.0))
                    .with(Metadata::CLAT, u64::from(self.clat));
                b[..8].copy_from_slice(&meta.0.to_le_bytes());
                b[8..10].copy_from_slice(&self.length.to_le_bytes());
                b[10..12].copy_from_slice(&self.filter.to_le_bytes());
                b[12..14].copy_from_slice(&(self.information as u16).to_le_bytes());
                b[14] = self.channel;
                b[15] = self.itg << 4;
            }
        }
        Ok(b.len())
    }
}
