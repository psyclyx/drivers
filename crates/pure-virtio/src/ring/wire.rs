//! On-the-wire ring structures (`include/uapi/linux/virtio_ring.h`): the
//! split descriptor, used element and event words, the packed descriptor
//! and event suppression structure. Pure little-endian codecs over byte
//! arrays, usable alone (a device model, a trace decoder).

use pure_hw::ByteSource;

/// `VRING_DESC_F_NEXT`: the chain continues at `next`.
pub const DESC_F_NEXT: u16 = 1;
/// `VRING_DESC_F_WRITE`: the device writes this buffer.
pub const DESC_F_WRITE: u16 = 2;
/// `VRING_DESC_F_INDIRECT`: the buffer is a table of descriptors.
pub const DESC_F_INDIRECT: u16 = 4;
/// `VRING_PACKED_DESC_F_AVAIL` as a shift.
pub const PACKED_DESC_F_AVAIL: u32 = 7;
/// `VRING_PACKED_DESC_F_USED` as a shift.
pub const PACKED_DESC_F_USED: u32 = 15;
/// `VRING_USED_F_NO_NOTIFY`: in `used.flags`, "don't kick me".
pub const USED_F_NO_NOTIFY: u16 = 1;
/// `VRING_AVAIL_F_NO_INTERRUPT`: in `avail.flags`, "don't interrupt me".
pub const AVAIL_F_NO_INTERRUPT: u16 = 1;
/// `VRING_PACKED_EVENT_FLAG_ENABLE`.
pub const PACKED_EVENT_FLAG_ENABLE: u16 = 0;
/// `VRING_PACKED_EVENT_FLAG_DISABLE`.
pub const PACKED_EVENT_FLAG_DISABLE: u16 = 1;
/// `VRING_PACKED_EVENT_FLAG_DESC`: event at `off_wrap`.
pub const PACKED_EVENT_FLAG_DESC: u16 = 2;
/// `VRING_PACKED_EVENT_F_WRAP_CTR`: bit of the wrap counter in `off_wrap`
/// and in the driver's `last_used_idx`.
pub const PACKED_EVENT_F_WRAP_CTR: u32 = 15;
/// Size of `struct vring_desc` and `struct vring_packed_desc`.
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 4;
/// Size of `struct vring_used_elem`.
pub const USED_ELEM_SIZE: usize = 8;
/// Size of `struct vring_packed_desc_event`.
pub const PACKED_EVENT_SIZE: usize = 4;

/// `struct vring_desc`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Desc {
    /// Buffer bus address.
    pub addr: u64,
    /// Buffer length.
    pub len: u32,
    /// `VRING_DESC_F_*`.
    pub flags: u16,
    /// Next descriptor if `DESC_F_NEXT`.
    pub next: u16,
}

impl Desc {
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[0..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..12].copy_from_slice(&self.len.to_le_bytes());
        b[12..14].copy_from_slice(&self.flags.to_le_bytes());
        b[14..16].copy_from_slice(&self.next.to_le_bytes());
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            addr: b.u64_at(0),
            len: b.u32_at(8),
            flags: b.u16_at(12),
            next: b.u16_at(14),
        }
    }
    /// Does the chain continue?
    #[inline(always)]
    #[must_use]
    pub const fn has_next(&self) -> bool {
        self.flags & DESC_F_NEXT != 0
    }
    /// Device-writable?
    #[inline(always)]
    #[must_use]
    pub const fn is_write(&self) -> bool {
        self.flags & DESC_F_WRITE != 0
    }
    /// An indirect table?
    #[inline(always)]
    #[must_use]
    pub const fn is_indirect(&self) -> bool {
        self.flags & DESC_F_INDIRECT != 0
    }
}

/// `struct vring_used_elem`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UsedElem {
    /// Head descriptor index of the chain.
    pub id: u32,
    /// Bytes written into the chain.
    pub len: u32,
}

impl UsedElem {
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; USED_ELEM_SIZE] {
        let mut b = [0u8; USED_ELEM_SIZE];
        b[0..4].copy_from_slice(&self.id.to_le_bytes());
        b[4..8].copy_from_slice(&self.len.to_le_bytes());
        b
    }
    /// Decode from 8 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            id: b.u32_at(0),
            len: b.u32_at(4),
        }
    }
}

/// `struct vring_packed_desc`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PackedDesc {
    /// Buffer bus address.
    pub addr: u64,
    /// Buffer length.
    pub len: u32,
    /// Buffer id (the driver's; echoed by the device in the used descriptor).
    pub id: u16,
    /// `VRING_DESC_F_*` plus the `AVAIL`/`USED` wrap bits.
    pub flags: u16,
}

impl PackedDesc {
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[0..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..12].copy_from_slice(&self.len.to_le_bytes());
        b[12..14].copy_from_slice(&self.id.to_le_bytes());
        b[14..16].copy_from_slice(&self.flags.to_le_bytes());
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            addr: b.u64_at(0),
            len: b.u32_at(8),
            id: b.u16_at(12),
            flags: b.u16_at(14),
        }
    }
}

/// Byte offset of the `flags` word inside a (split or packed) descriptor.
pub const DESC_FLAGS_OFFSET: usize = 14;
/// Byte offset of the `id` word inside a packed descriptor.
pub const PACKED_DESC_ID_OFFSET: usize = 12;
/// Byte offset of `len` inside a descriptor.
pub const DESC_LEN_OFFSET: usize = 8;

/// The `AVAIL`/`USED` flag pair for a wrap counter: the driver sets
/// `AVAIL = wrap` and `USED = !wrap` when making a descriptor available
/// (`avail_used_flags` in Linux).
#[inline(always)]
#[must_use]
pub const fn packed_avail_flags(avail_wrap: bool) -> u16 {
    if avail_wrap {
        1 << PACKED_DESC_F_AVAIL
    } else {
        1 << PACKED_DESC_F_USED
    }
}

/// `is_used_desc_packed()`: a descriptor is used when its `AVAIL` and
/// `USED` bits are equal and equal to the used wrap counter the driver
/// expects.
#[inline(always)]
#[must_use]
pub const fn packed_is_used(flags: u16, used_wrap: bool) -> bool {
    let avail = flags & (1 << PACKED_DESC_F_AVAIL) != 0;
    let used = flags & (1 << PACKED_DESC_F_USED) != 0;
    avail == used && used == used_wrap
}

/// The device side of [`packed_is_used`]: the flags it writes to mark a
/// descriptor used under its wrap counter (`AVAIL == USED == wrap`),
/// keeping the chain/write bits it was given.
#[inline(always)]
#[must_use]
pub const fn packed_used_flags(flags: u16, used_wrap: bool) -> u16 {
    let bits = (1u16 << PACKED_DESC_F_AVAIL) | (1u16 << PACKED_DESC_F_USED);
    if used_wrap {
        flags | bits
    } else {
        flags & !bits
    }
}

/// Is a packed descriptor available to the device under its avail wrap
/// counter (`AVAIL == wrap && USED != wrap`)?
#[inline(always)]
#[must_use]
pub const fn packed_is_avail(flags: u16, avail_wrap: bool) -> bool {
    let avail = flags & (1 << PACKED_DESC_F_AVAIL) != 0;
    let used = flags & (1 << PACKED_DESC_F_USED) != 0;
    avail == avail_wrap && used != avail_wrap
}

/// Pack a ring position and wrap counter into one `off_wrap`/
/// `last_used_idx` word (`idx | wrap << VRING_PACKED_EVENT_F_WRAP_CTR`).
#[inline(always)]
#[must_use]
pub const fn pack_off_wrap(idx: u16, wrap: bool) -> u16 {
    (idx & !(1 << PACKED_EVENT_F_WRAP_CTR)) | ((wrap as u16) << PACKED_EVENT_F_WRAP_CTR)
}

/// The position of a packed `off_wrap` word (`packed_last_used()`).
#[inline(always)]
#[must_use]
pub const fn off_wrap_idx(w: u16) -> u16 {
    w & !(1 << PACKED_EVENT_F_WRAP_CTR)
}

/// The wrap counter of a packed `off_wrap` word (`packed_used_wrap_counter()`).
#[inline(always)]
#[must_use]
pub const fn off_wrap_counter(w: u16) -> bool {
    w & (1 << PACKED_EVENT_F_WRAP_CTR) != 0
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_the_header() {
        let d = Desc {
            addr: 0x1122_3344_5566_7788,
            len: 0xaabb_ccdd,
            flags: DESC_F_NEXT | DESC_F_WRITE,
            next: 0x0102,
        };
        let b = d.encode();
        assert_eq!(&b[0..8], &0x1122_3344_5566_7788u64.to_le_bytes());
        assert_eq!(b[12], 3);
        assert_eq!(&b[14..16], &[2, 1]);
        assert!(d.has_next() && d.is_write() && !d.is_indirect());
        let p = PackedDesc {
            addr: 1,
            len: 2,
            id: 3,
            flags: 1 << PACKED_DESC_F_AVAIL,
        };
        assert_eq!(&p.encode()[12..16], &[3, 0, 0x80, 0]);
        assert_eq!(
            UsedElem { id: 7, len: 9 }.encode(),
            [7, 0, 0, 0, 9, 0, 0, 0]
        );
        assert_eq!(packed_avail_flags(true), 0x80);
        assert_eq!(packed_avail_flags(false), 0x8000);
        // A fresh (zeroed) ring: nothing is used under wrap 1.
        assert!(!packed_is_used(0, true));
        assert!(packed_is_used(0, false));
        assert!(packed_is_avail(0x80, true));
        assert!(!packed_is_avail(0x8080, true));
        assert_eq!(pack_off_wrap(5, true), 0x8005);
        assert_eq!(off_wrap_idx(0x8005), 5);
        assert!(off_wrap_counter(0x8005));
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn codecs_roundtrip(addr: u64, len: u32, flags: u16, next: u16, id: u32) {
            let d = Desc { addr, len, flags, next };
            prop_assert_eq!(Desc::decode(&d.encode()), d);
            let p = PackedDesc { addr, len, id: next, flags };
            prop_assert_eq!(PackedDesc::decode(&p.encode()), p);
            let u = UsedElem { id, len };
            prop_assert_eq!(UsedElem::decode(&u.encode()), u);
            let w = pack_off_wrap(next, flags & 1 != 0);
            prop_assert_eq!(off_wrap_idx(w), next & 0x7fff);
            prop_assert_eq!(off_wrap_counter(w), flags & 1 != 0);
            // The device's used marking is what the driver recognises.
            let wrap = flags & 1 != 0;
            prop_assert!(packed_is_used(packed_used_flags(flags, wrap), wrap));
            prop_assert!(!packed_is_used(packed_used_flags(flags, wrap), !wrap));
            prop_assert!(packed_is_avail(packed_avail_flags(wrap) | (flags & 7), wrap));
        }
    }
}
