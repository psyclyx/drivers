//! Data packet headers (Vol 4 Part E §5.4.2–5.4.5): ACL, synchronous
//! (SCO/eSCO) and isochronous, and the ACL fragmentation plan of
//! `hci_queue_acl`.

use super::{ACL_HDR_SIZE, ISO_HDR_SIZE, SCO_HDR_SIZE};

/// `ACL_START_NO_FLUSH`: first fragment of a non-flushable PDU (LE links).
pub const ACL_START_NO_FLUSH: u8 = 0x00;
/// `ACL_CONT`: continuing fragment.
pub const ACL_CONT: u8 = 0x01;
/// `ACL_START`: first fragment of an automatically-flushable PDU.
pub const ACL_START: u8 = 0x02;
/// `ACL_COMPLETE`: a complete PDU (controller to host only).
pub const ACL_COMPLETE: u8 = 0x03;
/// `ACL_ACTIVE_BCAST` (broadcast flag, in the upper two flag bits).
pub const ACL_ACTIVE_BCAST: u8 = 0x04;

/// `ISO_START`.
pub const ISO_START: u8 = 0x00;
/// `ISO_CONT`.
pub const ISO_CONT: u8 = 0x01;
/// `ISO_SINGLE`.
pub const ISO_SINGLE: u8 = 0x02;
/// `ISO_END`.
pub const ISO_END: u8 = 0x03;

/// The largest connection handle (12 bits; 0x0f00.. are reserved).
pub const MAX_HANDLE: u16 = 0x0eff;

/// `hci_handle_pack(handle, flags)`.
#[inline]
#[must_use]
pub const fn handle_pack(handle: u16, flags: u8) -> u16 {
    (handle & 0x0fff) | ((flags as u16 & 0x0f) << 12)
}

/// `struct hci_acl_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AclHeader {
    /// Connection handle (12 bits).
    pub handle: u16,
    /// Packet boundary flag (`ACL_START`, `ACL_CONT`, ..), 2 bits.
    pub pb: u8,
    /// Broadcast flag, 2 bits.
    pub bc: u8,
    /// Payload bytes.
    pub dlen: u16,
}

impl AclHeader {
    /// Decode `b[0..4]`.
    #[inline]
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        let h = b.get(..ACL_HDR_SIZE)?;
        let hf = u16::from_le_bytes([h[0], h[1]]);
        Some(Self {
            handle: hf & 0x0fff,
            pb: ((hf >> 12) & 0x3) as u8,
            bc: ((hf >> 14) & 0x3) as u8,
            dlen: u16::from_le_bytes([h[2], h[3]]),
        })
    }

    /// The four header bytes (fields truncated to their widths).
    #[inline]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; ACL_HDR_SIZE] {
        let hf = handle_pack(self.handle, (self.pb & 0x3) | ((self.bc & 0x3) << 2)).to_le_bytes();
        let d = self.dlen.to_le_bytes();
        [hf[0], hf[1], d[0], d[1]]
    }
}

/// `struct hci_sco_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ScoHeader {
    /// Connection handle.
    pub handle: u16,
    /// Packet status flag (erroneous-data reporting), 2 bits.
    pub status: u8,
    /// Payload bytes.
    pub dlen: u8,
}

impl ScoHeader {
    /// Decode `b[0..3]`.
    #[inline]
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        let h = b.get(..SCO_HDR_SIZE)?;
        let hf = u16::from_le_bytes([h[0], h[1]]);
        Some(Self {
            handle: hf & 0x0fff,
            status: ((hf >> 12) & 0x3) as u8,
            dlen: h[2],
        })
    }

    /// The three header bytes.
    #[inline]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; SCO_HDR_SIZE] {
        let hf = handle_pack(self.handle, self.status & 0x3).to_le_bytes();
        [hf[0], hf[1], self.dlen]
    }
}

/// `struct hci_iso_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct IsoHeader {
    /// Connection handle.
    pub handle: u16,
    /// Packet boundary flag (`ISO_START`..), 2 bits.
    pub pb: u8,
    /// Time stamp present.
    pub ts: bool,
    /// Payload bytes (14 bits).
    pub dlen: u16,
}

impl IsoHeader {
    /// Decode `b[0..4]`.
    #[inline]
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        let h = b.get(..ISO_HDR_SIZE)?;
        let hf = u16::from_le_bytes([h[0], h[1]]);
        Some(Self {
            handle: hf & 0x0fff,
            pb: ((hf >> 12) & 0x3) as u8,
            ts: hf & (1 << 14) != 0,
            dlen: u16::from_le_bytes([h[2], h[3]]) & 0x3fff,
        })
    }

    /// The four header bytes.
    #[inline]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; ISO_HDR_SIZE] {
        let hf = handle_pack(self.handle, (self.pb & 0x3) | ((self.ts as u8) << 2)).to_le_bytes();
        let d = (self.dlen & 0x3fff).to_le_bytes();
        [hf[0], hf[1], d[0], d[1]]
    }
}

/// One ACL packet of a PDU split by [`AclFragments`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fragment {
    /// Offset of the fragment's first payload byte in the PDU.
    pub offset: usize,
    /// Payload bytes in this packet (`<= mtu`).
    pub len: u16,
    /// Packet boundary flag for its header.
    pub pb: u8,
}

/// `hci_queue_acl`'s split of a PDU of `total` bytes into packets of at
/// most `mtu` bytes: the first carries `first_pb` (`ACL_START` or
/// `ACL_START_NO_FLUSH`), the rest `ACL_CONT`. A zero-length PDU is one
/// empty packet. `mtu` 0 yields nothing (the controller cannot take ACL
/// data).
#[derive(Debug, Clone)]
pub struct AclFragments {
    total: usize,
    mtu: u16,
    first_pb: u8,
    offset: usize,
    started: bool,
}

impl AclFragments {
    /// The plan for `total` payload bytes.
    #[inline]
    #[must_use]
    pub const fn new(total: usize, mtu: u16, first_pb: u8) -> Self {
        Self {
            total,
            mtu,
            first_pb,
            offset: 0,
            started: false,
        }
    }

    /// How many packets the PDU takes.
    #[inline]
    #[must_use]
    pub const fn count(total: usize, mtu: u16) -> usize {
        if mtu == 0 {
            0
        } else if total == 0 {
            1
        } else {
            total.div_ceil(mtu as usize)
        }
    }
}

impl Iterator for AclFragments {
    type Item = Fragment;

    #[inline]
    fn next(&mut self) -> Option<Fragment> {
        if self.mtu == 0 || (self.started && self.offset >= self.total) {
            return None;
        }
        let len = (self.total - self.offset).min(usize::from(self.mtu)) as u16;
        let f = Fragment {
            offset: self.offset,
            len,
            pb: if self.started {
                ACL_CONT
            } else {
                self.first_pb
            },
        };
        self.started = true;
        self.offset += usize::from(len);
        Some(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn acl_header_layout() {
        let h = AclHeader {
            handle: 0x0042,
            pb: ACL_START,
            bc: 0,
            dlen: 27,
        };
        assert_eq!(h.to_bytes(), [0x42, 0x20, 27, 0]);
        assert_eq!(AclHeader::parse(&h.to_bytes()), Some(h));
        assert_eq!(AclHeader::parse(&[1, 2, 3]), None);
    }

    #[test]
    fn fragments_split_like_hci_queue_acl() {
        let v: Vec<_> = AclFragments::new(2500, 1021, ACL_START).collect();
        assert_eq!(v.len(), 3);
        assert_eq!(
            v[0],
            Fragment {
                offset: 0,
                len: 1021,
                pb: ACL_START
            }
        );
        assert_eq!(
            v[1],
            Fragment {
                offset: 1021,
                len: 1021,
                pb: ACL_CONT
            }
        );
        assert_eq!(
            v[2],
            Fragment {
                offset: 2042,
                len: 458,
                pb: ACL_CONT
            }
        );
        assert_eq!(AclFragments::new(0, 27, ACL_START_NO_FLUSH).count(), 1);
        assert_eq!(AclFragments::new(10, 0, ACL_START).count(), 0);
    }

    proptest! {
        #[test]
        fn acl_roundtrip(handle in 0u16..0x1000, pb in 0u8..4, bc in 0u8..4, dlen in any::<u16>()) {
            let h = AclHeader { handle, pb, bc, dlen };
            prop_assert_eq!(AclHeader::parse(&h.to_bytes()), Some(h));
        }

        #[test]
        fn sco_iso_roundtrip(handle in 0u16..0x1000, f in 0u8..4, ts in any::<bool>(), d8 in any::<u8>(), d14 in 0u16..0x4000) {
            let s = ScoHeader { handle, status: f, dlen: d8 };
            prop_assert_eq!(ScoHeader::parse(&s.to_bytes()), Some(s));
            let i = IsoHeader { handle, pb: f, ts, dlen: d14 };
            prop_assert_eq!(IsoHeader::parse(&i.to_bytes()), Some(i));
        }

        /// The fragments tile the PDU exactly, in order, each within the
        /// MTU, first flag first and `ACL_CONT` after.
        #[test]
        fn fragments_tile(total in 0usize..5000, mtu in 1u16..2000, first in prop_oneof![Just(ACL_START), Just(ACL_START_NO_FLUSH)]) {
            let v: Vec<_> = AclFragments::new(total, mtu, first).collect();
            prop_assert_eq!(v.len(), AclFragments::count(total, mtu));
            let mut off = 0;
            for (i, f) in v.iter().enumerate() {
                prop_assert_eq!(f.offset, off);
                prop_assert!(f.len <= mtu);
                prop_assert_eq!(f.pb, if i == 0 { first } else { ACL_CONT });
                if i + 1 < v.len() { prop_assert_eq!(f.len, mtu); }
                off += usize::from(f.len);
            }
            prop_assert_eq!(off, total);
        }
    }
}
