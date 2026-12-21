//! Uplink packet descriptor and quota policy.
use super::{CP_PADDING, MASK36};
use crate::{Error, Result};
use core::num::NonZeroU16;
use hw::ByteSource;

/// Owner of uplink burst-end markers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// AP marks every quota and the final packet in a batch.
    Host(NonZeroU16),
    /// CP handles the end bit.
    Peer,
}
impl End {
    /// Whether to mark a zero-based descriptor in a newly published
    /// batch. Linux pktproc_ul_update_fore_ptr.
    pub const fn mark(self, index: u32, count: u32) -> bool {
        match self {
            Self::Host(quota) if index < count => {
                index + 1 == count || (index + 1).is_multiple_of(quota.get() as u32)
            }
            _ => false,
        }
    }
}
hw::bitfield! {
    /// Sixth descriptor word.
    pub struct TxControl(u32){
        /// Hardware control.
        HARDWARE:[0],
        /// Fragmented packet.
        SEGMENTED:[1],
        /// Segment index.
        SEGMENT:[4..6],
        /// Raw IP channel.
        CHANNEL:[8..16],
        /// AP-to-CP packet information.
        INFO:[16..32],
    }
}
/// One packed 32-byte transmit descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tx {
    /// Data buffer address in bytes.
    pub address: u64,
    /// Segment length including negotiated padding.
    pub length: u32,
    /// Total packet length including negotiated padding.
    pub total: u32,
    /// AP-to-CP PBP field.
    pub pbp: u16,
    /// Terminate the batch or quota here.
    pub last: bool,
    /// Channel and segment controls.
    pub control: TxControl,
}
impl Tx {
    /// Descriptor stride in bytes.
    pub const STRIDE: usize = 32;
    /// Offset of the AP end bit, written before publishing the group.
    pub const END: usize = 16;
    /// Prepare an unsegmented payload.
    pub fn single(address: u64, channel: u8, payload: usize, pad: bool) -> Result<Self> {
        if channel == 0 || channel == 255 {
            return Err(Error::Channel);
        }
        if payload == 0 || payload > 0xf_ffff {
            return Err(Error::Length);
        }
        let length = payload as u32 + if pad { CP_PADDING } else { 0 };
        let descriptor = Self {
            address,
            length,
            total: length,
            pbp: 0,
            last: false,
            control: TxControl(0).with(TxControl::CHANNEL, u32::from(channel)),
        };
        descriptor.validate()?;
        Ok(descriptor)
    }
    fn validate(self) -> Result<()> {
        if self.length == 0 || self.total < self.length || self.total > 0xf_ffff {
            return Err(Error::Length);
        }
        if self.address > MASK36 || self.control.0 & 0xcc != 0 {
            return Err(Error::Field);
        }
        Ok(())
    }
    /// Logical channel identifier.
    pub const fn channel(self) -> u8 {
        self.control.get(TxControl::CHANNEL) as u8
    }
    /// Parse a complete descriptor.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self> {
        if b.len() < Self::STRIDE {
            return Err(Error::Short);
        }
        let d = Self {
            length: b.u32_at(0) & 0xf_ffff,
            total: b.u32_at(4) & 0xf_ffff,
            address: b.u64_at(8) & MASK36,
            pbp: b.u16_at(14),
            last: b.u32_at(16) & 1 != 0,
            control: TxControl(b.u32_at(20)),
        };
        d.validate()?;
        Ok(d)
    }
    /// Encode with zero reserved words.
    pub fn encode(self) -> Result<[u8; Self::STRIDE]> {
        self.validate()?;
        let mut b = [0; Self::STRIDE];
        b[..4].copy_from_slice(&self.length.to_le_bytes());
        b[4..8].copy_from_slice(&self.total.to_le_bytes());
        b[8..16].copy_from_slice(&(self.address | (u64::from(self.pbp) << 48)).to_le_bytes());
        b[16] = u8::from(self.last);
        b[20..24].copy_from_slice(&self.control.0.to_le_bytes());
        Ok(b)
    }
}
