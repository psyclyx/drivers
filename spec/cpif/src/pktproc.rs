//! Packet processor queue records and descriptors.
//!
//! linux: `link_rx_pktproc.{c,h}` and `link_tx_pktproc.{c,h}`.
//! Structures are packed little-endian. Only queue *bases* can use
//! 16-byte units. Individual descriptors always carry byte addresses.
use crate::{Error, Result};
use hw::ByteSource;
mod rx;
mod tx;
pub use rx::{Lro, Metadata, Rx, RxFormat, Status};
pub use tx::{End, Tx, TxControl};

/// Maximum number of receive queues.
pub const MAX_RX: u8 = 4;
/// Maximum number of transmit queues.
pub const MAX_TX: u8 = 2;
/// Extra CP-reported size on links requiring uplink padding.
pub const CP_PADDING: u32 = 76;
/// High priority ACK queue slot size, the next power of two above
/// 512 plus [`CP_PADDING`].
pub const HIGH_PRIORITY: u16 = 1024;
/// Bytes in each queue record.
pub const RECORD: usize = 20;
/// Offset of the AP-to-CP cursor except in downlink ring mode.
pub const FORE: usize = 12;
/// Offset of the CP-to-AP cursor except in downlink ring mode.
pub const REAR: usize = 16;
const MASK36: u64 = (1 << 36) - 1;

hw::bitfield! {
    /// Downlink v2 parameter word. V1 has just one queue record.
    pub struct RxInfo(u32){
        /// Queue count.
        QUEUES:[0..4],
        /// Ring or socket descriptor mode.
        MODE:[4..6],
        /// Dedicated IRQs.
        IRQ:[6..8],
        /// Largest payload in bytes.
        SIZE:[8..24],
    }
}
impl RxInfo {
    /// Validate and encode the downlink configuration.
    pub const fn new(queues: u8, mode: RxFormat, exclusive: bool, size: u16) -> Result<Self> {
        if queues == 0 || queues > MAX_RX || size == 0 {
            return Err(Error::Field);
        }
        Ok(Self(0)
            .with(Self::QUEUES, queues as u32)
            .with(Self::MODE, mode as u32)
            .with(Self::IRQ, exclusive as u32)
            .with(Self::SIZE, size as u32))
    }
}
hw::bitfield! {
    /// Uplink parameter word. A second word holds the 16-bit CP quota.
    pub struct TxInfo(u32){
        /// Queue count.
        QUEUES:[0..4],
        /// Uplink mode.
        MODE:[4..8],
        /// Largest payload in bytes.
        SIZE:[8..24],
        /// CP controls the end bit.
        CP_END:[24],
    }
}
impl TxInfo {
    /// Set only the AP-owned queue count.
    pub const fn queues(self, count: u8) -> Result<Self> {
        if count == 0 || count > MAX_TX {
            return Err(Error::Field);
        }
        Ok(self.with(Self::QUEUES, count as u32))
    }
    /// Resolve burst termination policy from the CP response.
    pub const fn end(self, quota: u32) -> Result<End> {
        if self.get(Self::CP_END) != 0 {
            Ok(End::Peer)
        } else if let Some(n) = core::num::NonZeroU16::new(quota as u16) {
            Ok(End::Host(n))
        } else {
            Err(Error::Field)
        }
    }
}
/// How the modem interprets the two 32-bit queue base fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Address {
    /// Byte addresses.
    Bits32,
    /// Addresses in 16-byte units.
    Bits36,
}
impl Address {
    /// Encode without losing address bits.
    pub const fn encode(self, value: u64) -> Result<u32> {
        let word = match self {
            Self::Bits32 => value,
            Self::Bits36 if value.is_multiple_of(16) => value >> 4,
            Self::Bits36 => return Err(Error::Field),
        };
        if word > u32::MAX as u64 {
            return Err(Error::Field);
        }
        Ok(word as u32)
    }
    /// Decode a recorded base in bytes.
    pub const fn decode(self, value: u32) -> u64 {
        match self {
            Self::Bits32 => value as u64,
            Self::Bits36 => (value as u64) << 4,
        }
    }
}
/// Shared queue record used by both directions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Queue {
    /// Descriptor base in the modem address space.
    pub descriptors: u64,
    /// Entries including the reserved empty one.
    pub count: u32,
    /// Payload buffer base in the modem address space.
    pub buffers: u64,
    /// Producer cursor.
    pub fore: u32,
    /// Consumer cursor.
    pub rear: u32,
}
impl Queue {
    /// Require room for the empty entry and two in-range cursors.
    pub const fn validate(self) -> Result<()> {
        if self.count < 2 || self.fore >= self.count || self.rear >= self.count {
            return Err(Error::Field);
        }
        Ok(())
    }
    /// Encode the packed queue record.
    pub fn encode(self, address: Address) -> Result<[u8; RECORD]> {
        self.validate()?;
        let mut b = [0; RECORD];
        b[..4].copy_from_slice(&address.encode(self.descriptors)?.to_le_bytes());
        b[4..8].copy_from_slice(&self.count.to_le_bytes());
        b[8..12].copy_from_slice(&address.encode(self.buffers)?.to_le_bytes());
        b[FORE..REAR].copy_from_slice(&self.fore.to_le_bytes());
        b[REAR..].copy_from_slice(&self.rear.to_le_bytes());
        Ok(b)
    }
    /// Parse and validate one queue record.
    pub fn parse<B: ByteSource + ?Sized>(address: Address, b: &B) -> Result<Self> {
        if b.len() < RECORD {
            return Err(Error::Short);
        }
        let info = Self {
            descriptors: address.decode(b.u32_at(0)),
            count: b.u32_at(4),
            buffers: address.decode(b.u32_at(8)),
            fore: b.u32_at(FORE),
            rear: b.u32_at(REAR),
        };
        info.validate()?;
        Ok(info)
    }
}
