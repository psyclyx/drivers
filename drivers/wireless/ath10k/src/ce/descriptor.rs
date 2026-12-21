//! 64-bit Copy Engine descriptor fields.
//! linux: `_ath10k_ce_send_nolock_64` and `__ath10k_ce_rx_post_buf_64`.
use crate::{Profile, Result, error::FRAME};
use hw::{BusAddr, ByteSource, Segment};

/// Highest bus byte accessible through the SNOC DMA mask.
pub const MAX_ADDRESS: u64 = (1 << 35) - 1;
/// Nonempty bus range inside the 35-bit address space.
#[must_use]
pub const fn valid_range(addr: BusAddr, len: usize) -> bool {
    len != 0 && addr.0 <= MAX_ADDRESS && len as u64 <= MAX_ADDRESS - addr.0 + 1
}
const CE_SEND_FLAG_GATHER: u64 = 1 << 48;
const CE_WCN3990_DESC_FLAGS_GATHER: u64 = 1 << 63;
const GATHER: u64 = CE_SEND_FLAG_GATHER | CE_WCN3990_DESC_FLAGS_GATHER;

/// CE data attributes for the ICNSS2 Ethernet transmit path.
/// linux: qcacld-3.0 ol_htt_tx_api.h and htt_tx_desc_init.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Classifier {
    pub(crate) dot3: bool,
    pub(crate) enabled: bool,
}

impl Classifier {
    const fn attributes(self, header: u16) -> u32 {
        let kind = if self.dot3 { 3 } else { 2 };
        (self.enabled as u32) << 5 | kind << 6 | (header as u32) << 16
    }
}

/// A receive or transmit descriptor in host byte order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Descriptor {
    /// Payload DMA address.
    pub addr: BusAddr,
    /// Available bytes, zero until a posted receive completes.
    pub bytes: u16,
    /// Bits 15..4 of the last halfword before the hash.
    pub metadata: u16,
    /// Another fragment follows.
    pub gather: bool,
    /// Hardware Toeplitz result.
    pub hash: u32,
}
impl Descriptor {
    /// Bytes per ring entry.
    pub const SIZE: usize = 16;
    /// Source descriptor. The gather indication goes in both the high
    /// address word and the low bit of the descriptor flags.
    #[inline]
    pub fn source(segment: Segment, metadata: u16, gather: bool) -> Result<Self> {
        if metadata >= 4096
            || segment.len > u32::from(u16::MAX)
            || !valid_range(segment.addr, segment.len as usize)
        {
            return Err(FRAME);
        }
        Ok(Self {
            addr: segment.addr,
            bytes: segment.len as u16,
            metadata,
            gather,
            hash: 0,
        })
    }
    /// Posted destination descriptor.
    #[inline]
    pub fn destination(addr: BusAddr) -> Result<Self> {
        if addr.0 > MAX_ADDRESS {
            return Err(FRAME);
        }
        Ok(Self {
            addr,
            bytes: 0,
            metadata: 0,
            gather: false,
            hash: 0,
        })
    }
    /// Encode a descriptor, preserving the 35-bit bus address.
    #[inline]
    #[must_use]
    pub fn encode(self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        let addr = (self.addr.0 & MAX_ADDRESS) | if self.gather { GATHER } else { 0 };
        let flags = (self.metadata << 4) | u16::from(self.gather);
        b[..8].copy_from_slice(&addr.to_le_bytes());
        b[8..10].copy_from_slice(&self.bytes.to_le_bytes());
        b[10..12].copy_from_slice(&flags.to_le_bytes());
        b[12..].copy_from_slice(&self.hash.to_le_bytes());
        b
    }
    // linux: hif/src/ce/ce_internal.h CE_src_desc and
    // ce_service_legacy.c ce_send_fast. For ICNSS2 the gather bit
    // lives in word 1, the endpoint ID occupies the whole upper
    // half of word 2 and only the first fragment carries an offset.
    #[inline]
    pub(super) fn encode_for(
        self,
        profile: Profile,
        class: Option<Classifier>,
    ) -> [u8; Self::SIZE] {
        if matches!(profile, Profile::Ath10k) {
            return self.encode();
        }
        let mut b = [0; Self::SIZE];
        let offset = if self.gather { self.bytes } else { 0 };
        let attributes = class.map_or(0, |value| value.attributes(offset));
        let flags = u64::from(attributes) << 32 | u64::from(self.gather) << 63;
        b[..8].copy_from_slice(&((self.addr.0 & MAX_ADDRESS) | flags).to_le_bytes());
        b[8..10].copy_from_slice(&self.bytes.to_le_bytes());
        b[10..12].copy_from_slice(&self.metadata.to_le_bytes());
        b
    }

    /// Decode the descriptor at `off`, including its hardware hash.
    #[inline]
    #[must_use]
    pub fn decode(b: &(impl ByteSource + ?Sized), off: usize) -> Option<Self> {
        if off.checked_add(Self::SIZE)? > b.len() {
            return None;
        }
        let flags = b.u16_at(off + 10);
        Some(Self {
            addr: BusAddr(b.u64_at(off) & MAX_ADDRESS),
            bytes: b.u16_at(off + 8),
            metadata: flags >> 4,
            gather: flags & 1 != 0,
            hash: b.u32_at(off + 12),
        })
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(17)]
fn compact_attributes_preserve_address_and_eid() {
    let addr = BusAddr(kani::any());
    kani::assume(addr.0 <= MAX_ADDRESS - 64);
    let eid: u8 = kani::any();
    let gather = kani::any();
    let len = if gather { 28 } else { 64 };
    let d = Descriptor::source(Segment::new(addr, len), u16::from(eid), gather).unwrap();
    let dot3 = kani::any();
    let enabled = kani::any();
    let b = d.encode_for(Profile::ADRASTEA, Some(Classifier { dot3, enabled }));
    assert_eq!(b.u64_at(0) & ((1u64 << 37) - 1), addr.0);
    assert_eq!(b.u16_at(10), u16::from(eid));
    assert_eq!(b.u32_at(4) >> 31, u32::from(gather));
    assert_eq!(b.u32_at(4) >> 16 & 0xfff, if gather { 28 } else { 0 });
    assert_eq!(b[4] >> 6, if dot3 { 3 } else { 2 });
    assert_eq!((b[4] >> 5) & 1, u8::from(enabled));
}
