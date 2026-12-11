//! Scatter Gather List descriptors (NVMe base spec §4.4; Linux
//! `struct nvme_sgl_desc`, `NVME_SGL_FMT_*`).
//!
//! A descriptor is 16 bytes: a 64-bit address, a 32-bit length, three
//! reserved bytes and an identifier byte whose high nibble is the type and
//! low nibble the subtype (0 = address).

/// SGL descriptor types (high nibble of byte 15; `NVME_SGL_FMT_*_DESC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SglType {
    /// Data Block: `length` bytes at `addr` (`NVME_SGL_FMT_DATA_DESC`).
    DataBlock = 0x0,
    /// Bit Bucket: skip `length` bytes of the transfer.
    BitBucket = 0x1,
    /// Segment: `length` bytes of further descriptors at `addr`
    /// (`NVME_SGL_FMT_SEG_DESC`).
    Segment = 0x2,
    /// Last Segment: as Segment, and the final one
    /// (`NVME_SGL_FMT_LAST_SEG_DESC`).
    LastSegment = 0x3,
    /// Keyed Data Block (fabrics).
    KeyedDataBlock = 0x4,
    /// Transport Data Block (fabrics, NVMe 2.0).
    TransportDataBlock = 0x5,
    /// Vendor specific.
    Vendor = 0xf,
}

impl SglType {
    /// From the type nibble; unknown values map to [`SglType::Vendor`].
    #[must_use]
    pub const fn from_nibble(n: u8) -> Self {
        match n & 0xf {
            0x0 => Self::DataBlock,
            0x1 => Self::BitBucket,
            0x2 => Self::Segment,
            0x3 => Self::LastSegment,
            0x4 => Self::KeyedDataBlock,
            0x5 => Self::TransportDataBlock,
            _ => Self::Vendor,
        }
    }
}

/// One SGL descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SglDescriptor {
    /// Bus address of the data block or segment.
    pub addr: u64,
    /// Length in bytes.
    pub length: u32,
    /// Descriptor type.
    pub kind: SglType,
}

impl SglDescriptor {
    /// Size of one encoded descriptor.
    pub const SIZE: usize = 16;

    /// A Data Block descriptor (Linux `nvme_pci_sgl_set_data()`).
    #[must_use]
    pub const fn data_block(addr: u64, length: u32) -> Self {
        Self {
            addr,
            length,
            kind: SglType::DataBlock,
        }
    }
    /// A Last Segment descriptor covering `entries` descriptors at `addr`
    /// (Linux `nvme_pci_sgl_set_seg()`).
    #[must_use]
    pub const fn last_segment(addr: u64, entries: u32) -> Self {
        Self {
            addr,
            length: entries * Self::SIZE as u32,
            kind: SglType::LastSegment,
        }
    }
    /// A (non-final) Segment descriptor covering `entries` descriptors.
    #[must_use]
    pub const fn segment(addr: u64, entries: u32) -> Self {
        Self {
            addr,
            length: entries * Self::SIZE as u32,
            kind: SglType::Segment,
        }
    }
    /// Encode; subtype is always 0 (address).
    #[must_use]
    pub const fn to_bytes(self) -> [u8; Self::SIZE] {
        let a = self.addr.to_le_bytes();
        let l = self.length.to_le_bytes();
        [
            a[0],
            a[1],
            a[2],
            a[3],
            a[4],
            a[5],
            a[6],
            a[7],
            l[0],
            l[1],
            l[2],
            l[3],
            0,
            0,
            0,
            (self.kind as u8) << 4,
        ]
    }
    /// Decode.
    #[must_use]
    pub const fn from_bytes(b: [u8; Self::SIZE]) -> Self {
        Self {
            addr: u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]),
            length: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            kind: SglType::from_nibble(b[15] >> 4),
        }
    }
    /// Number of descriptors a Segment/Last Segment points at.
    #[must_use]
    pub const fn entries(self) -> u32 {
        self.length / Self::SIZE as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_type_encoding() {
        // sge->type = NVME_SGL_FMT_LAST_SEG_DESC << 4
        let b = SglDescriptor::last_segment(0x1000, 3).to_bytes();
        assert_eq!(b[15], 0x30);
        assert_eq!(&b[8..12], &48u32.to_le_bytes());
        assert_eq!(SglDescriptor::data_block(1, 2).to_bytes()[15], 0);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn roundtrip(addr: u64, length: u32, t in 0u8..6) {
            let d = SglDescriptor { addr, length, kind: SglType::from_nibble(t) };
            prop_assert_eq!(SglDescriptor::from_bytes(d.to_bytes()), d);
        }
    }
}
