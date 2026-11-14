//! virtio-blk on-the-wire structures (`include/uapi/linux/virtio_blk.h`):
//! the request header, the status byte, discard/write-zeroes ranges, the
//! configuration space offsets. Pure codecs over bytes.

use pure_hw::ByteSource;

/// `VIRTIO_BLK_T_IN`: read.
pub const T_IN: u32 = 0;
/// `VIRTIO_BLK_T_OUT`: write.
pub const T_OUT: u32 = 1;
/// `VIRTIO_BLK_T_FLUSH`.
pub const T_FLUSH: u32 = 4;
/// `VIRTIO_BLK_T_GET_ID`.
pub const T_GET_ID: u32 = 8;
/// `VIRTIO_BLK_T_DISCARD`.
pub const T_DISCARD: u32 = 11;
/// `VIRTIO_BLK_T_WRITE_ZEROES`.
pub const T_WRITE_ZEROES: u32 = 13;
/// `VIRTIO_BLK_T_SECURE_ERASE`.
pub const T_SECURE_ERASE: u32 = 14;
/// `VIRTIO_BLK_S_OK`.
pub const S_OK: u8 = 0;
/// `VIRTIO_BLK_S_IOERR`.
pub const S_IOERR: u8 = 1;
/// `VIRTIO_BLK_S_UNSUPP`.
pub const S_UNSUPP: u8 = 2;
/// `VIRTIO_BLK_ID_BYTES`.
pub const ID_BYTES: usize = 20;
/// `SECTOR_SHIFT`: virtio-blk sectors are 512 bytes whatever the block size.
pub const SECTOR_SHIFT: u32 = 9;
/// `SECTOR_SIZE`.
pub const SECTOR_SIZE: u32 = 1 << SECTOR_SHIFT;
/// `sizeof(struct virtio_blk_outhdr)`.
pub const OUT_HDR_LEN: usize = 16;
/// The in-header for every request this crate issues: one status byte.
pub const STATUS_LEN: usize = 1;
/// `sizeof(struct virtio_blk_discard_write_zeroes)`.
pub const DISCARD_SEGMENT_LEN: usize = 16;
/// `VIRTIO_BLK_WRITE_ZEROES_FLAG_UNMAP`.
pub const WRITE_ZEROES_FLAG_UNMAP: u32 = 1;

/// `struct virtio_blk_outhdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OutHdr {
    /// `VIRTIO_BLK_T_*`.
    pub type_: u32,
    /// I/O priority.
    pub ioprio: u32,
    /// Start sector (512-byte units).
    pub sector: u64,
}

impl OutHdr {
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; OUT_HDR_LEN] {
        let mut b = [0u8; OUT_HDR_LEN];
        b[0..4].copy_from_slice(&self.type_.to_le_bytes());
        b[4..8].copy_from_slice(&self.ioprio.to_le_bytes());
        b[8..16].copy_from_slice(&self.sector.to_le_bytes());
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            type_: b.u32_at(0),
            ioprio: b.u32_at(4),
            sector: b.u64_at(8),
        }
    }
}

/// The request status byte (`virtblk_result()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// `VIRTIO_BLK_S_OK`.
    Ok,
    /// `VIRTIO_BLK_S_IOERR`.
    IoErr,
    /// `VIRTIO_BLK_S_UNSUPP`.
    Unsupp,
    /// Anything else (zone statuses; Linux maps them to I/O errors).
    Other(u8),
}

impl Status {
    /// Decode.
    #[inline]
    #[must_use]
    pub const fn from_byte(b: u8) -> Self {
        match b {
            S_OK => Self::Ok,
            S_IOERR => Self::IoErr,
            S_UNSUPP => Self::Unsupp,
            o => Self::Other(o),
        }
    }
    /// The byte.
    #[inline]
    #[must_use]
    pub const fn to_byte(self) -> u8 {
        match self {
            Self::Ok => S_OK,
            Self::IoErr => S_IOERR,
            Self::Unsupp => S_UNSUPP,
            Self::Other(o) => o,
        }
    }
    /// Success?
    #[inline]
    #[must_use]
    pub const fn is_ok(self) -> bool {
        matches!(self, Self::Ok)
    }
}

/// `struct virtio_blk_discard_write_zeroes`: one range of a discard,
/// write-zeroes or secure-erase request.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DiscardSegment {
    /// Start sector.
    pub sector: u64,
    /// Sectors.
    pub num_sectors: u32,
    /// `VIRTIO_BLK_WRITE_ZEROES_FLAG_UNMAP` or 0.
    pub flags: u32,
}

impl DiscardSegment {
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; DISCARD_SEGMENT_LEN] {
        let mut b = [0u8; DISCARD_SEGMENT_LEN];
        b[0..8].copy_from_slice(&self.sector.to_le_bytes());
        b[8..12].copy_from_slice(&self.num_sectors.to_le_bytes());
        b[12..16].copy_from_slice(&self.flags.to_le_bytes());
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            sector: b.u64_at(0),
            num_sectors: b.u32_at(8),
            flags: b.u32_at(12),
        }
    }
}

/// `struct virtio_blk_config` field offsets.
pub mod config {
    /// `capacity` (u64, 512-byte sectors).
    pub const CAPACITY: usize = 0;
    /// `size_max` (u32, `VIRTIO_BLK_F_SIZE_MAX`).
    pub const SIZE_MAX: usize = 8;
    /// `seg_max` (u32, `VIRTIO_BLK_F_SEG_MAX`).
    pub const SEG_MAX: usize = 12;
    /// `geometry.cylinders` (u16).
    pub const GEOMETRY_CYLINDERS: usize = 16;
    /// `geometry.heads` (u8).
    pub const GEOMETRY_HEADS: usize = 18;
    /// `geometry.sectors` (u8).
    pub const GEOMETRY_SECTORS: usize = 19;
    /// `blk_size` (u32, `VIRTIO_BLK_F_BLK_SIZE`).
    pub const BLK_SIZE: usize = 20;
    /// `physical_block_exp` (u8, `VIRTIO_BLK_F_TOPOLOGY`).
    pub const PHYSICAL_BLOCK_EXP: usize = 24;
    /// `alignment_offset` (u8).
    pub const ALIGNMENT_OFFSET: usize = 25;
    /// `min_io_size` (u16).
    pub const MIN_IO_SIZE: usize = 26;
    /// `opt_io_size` (u32).
    pub const OPT_IO_SIZE: usize = 28;
    /// `wce` (u8, `VIRTIO_BLK_F_CONFIG_WCE`).
    pub const WCE: usize = 32;
    /// `num_queues` (u16, `VIRTIO_BLK_F_MQ`).
    pub const NUM_QUEUES: usize = 34;
    /// `max_discard_sectors` (u32, `VIRTIO_BLK_F_DISCARD`).
    pub const MAX_DISCARD_SECTORS: usize = 36;
    /// `max_discard_seg` (u32).
    pub const MAX_DISCARD_SEG: usize = 40;
    /// `discard_sector_alignment` (u32).
    pub const DISCARD_SECTOR_ALIGNMENT: usize = 44;
    /// `max_write_zeroes_sectors` (u32, `VIRTIO_BLK_F_WRITE_ZEROES`).
    pub const MAX_WRITE_ZEROES_SECTORS: usize = 48;
    /// `max_write_zeroes_seg` (u32).
    pub const MAX_WRITE_ZEROES_SEG: usize = 52;
    /// `write_zeroes_may_unmap` (u8).
    pub const WRITE_ZEROES_MAY_UNMAP: usize = 56;
    /// `max_secure_erase_sectors` (u32, `VIRTIO_BLK_F_SECURE_ERASE`).
    pub const MAX_SECURE_ERASE_SECTORS: usize = 60;
    /// `max_secure_erase_seg` (u32).
    pub const MAX_SECURE_ERASE_SEG: usize = 64;
    /// `secure_erase_sector_alignment` (u32).
    pub const SECURE_ERASE_SECTOR_ALIGNMENT: usize = 68;
    /// Bytes up to and including the secure-erase fields.
    pub const LEN: usize = 72;
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_the_header() {
        let h = OutHdr {
            type_: T_OUT,
            ioprio: 0,
            sector: 0x1_0000_0008,
        };
        let b = h.encode();
        assert_eq!(&b[..4], &[1, 0, 0, 0]);
        assert_eq!(&b[8..16], &0x1_0000_0008u64.to_le_bytes());
        assert_eq!(Status::from_byte(0), Status::Ok);
        assert_eq!(Status::from_byte(2), Status::Unsupp);
        assert_eq!(Status::from_byte(7), Status::Other(7));
        assert!(Status::Ok.is_ok() && !Status::IoErr.is_ok());
        assert_eq!(config::WCE, 32);
        assert_eq!(config::MAX_DISCARD_SECTORS, 36);
        assert_eq!(config::WRITE_ZEROES_MAY_UNMAP, 56);
        assert_eq!(config::SECURE_ERASE_SECTOR_ALIGNMENT, 68);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn codecs_roundtrip(t: u32, p: u32, s: u64, n: u32, f: u32, st: u8) {
            let h = OutHdr { type_: t, ioprio: p, sector: s };
            prop_assert_eq!(OutHdr::decode(&h.encode()), h);
            let d = DiscardSegment { sector: s, num_sectors: n, flags: f };
            prop_assert_eq!(DiscardSegment::decode(&d.encode()), d);
            prop_assert_eq!(Status::from_byte(st).to_byte(), st);
        }
    }
}
