//! The firmware image as the host hands it to the device (`boot.c`): the
//! caller owns the bytes and the DMA memory they sit in; the core only
//! sees [`Segment`]s and writes the BHIe vector table into a buffer the
//! caller lends it.
//!
//! The pure decisions `mhi_fw_load_handler()` makes about a firmware
//! file are functions here: how much of it is the SBL (`sbl_size`
//! clamped to the file), whether a second ELF image follows the SBL (then
//! only that image goes over BHIe), and how many `seg_len` segments the
//! image needs (`mhi_alloc_bhie_table()`).

use hw::{BusAddr, DmaBuffer, Segment};

use crate::error::{Invalid, Result};
use crate::wire::{BhiVecEntry, VEC_ENTRY_SIZE};

/// `ELFMAG`.
pub const ELFMAG: [u8; 4] = [0x7f, b'E', b'L', b'F'];

/// What to download, in which memory.
#[derive(Debug)]
pub struct Image<'a, D = NoVector> {
    /// The image BHI sends (`FwLoad::Bhi`: the whole image; `FwLoad::Fbc`:
    /// the SBL, the first [`FbcSplit::sbl_len`] bytes). The caller has
    /// written and `sync_for_device`d it.
    pub sbl: Option<Segment>,
    /// The image BHIe sends (`FwLoad::Bhie`/`Fbc`).
    pub amss: Option<Bhie<'a, D>>,
}

impl Image<'_, NoVector> {
    /// A BHI-only image.
    #[must_use]
    pub const fn bhi(sbl: Segment) -> Self {
        Self {
            sbl: Some(sbl),
            amss: None,
        }
    }
    /// No image: a device already in mission mode (or a test that expects
    /// the load to be refused).
    #[must_use]
    pub const fn none() -> Self {
        Self {
            sbl: None,
            amss: None,
        }
    }
}

/// A BHIe image: its segments (each at most `seg_len` bytes, in DMA
/// memory the caller filled and synced) and the buffer the core writes
/// the vector table into (`img_info->bhi_vec`, the last entry of
/// `mhi_alloc_bhie_table()`'s allocation).
#[derive(Debug)]
pub struct Bhie<'a, D> {
    /// The image, in order.
    pub segments: &'a [Segment],
    /// At least `segments.len() * 16` bytes, 16-byte aligned.
    pub vector: &'a mut D,
}

/// A vector buffer that is never used: the type of [`Image::bhi`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NoVector;

impl DmaBuffer for NoVector {
    fn bus_addr(&self) -> BusAddr {
        BusAddr(0)
    }
    fn len(&self) -> usize {
        0
    }
    fn read_bytes(&self, _: usize, dst: &mut [u8]) {
        dst.fill(0);
    }
    fn write_bytes(&mut self, _: usize, _: &[u8]) {}
}

/// How `mhi_fw_load_handler()` splits a firmware file for an FBC load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FbcSplit {
    /// Bytes sent over BHI: `min(sbl_size, file length)`.
    pub sbl_len: usize,
    /// Where the BHIe image starts: `sbl_size` when a second ELF header
    /// sits there ("Some FW combine two separate ELF images"), else 0.
    pub amss_offset: usize,
}

/// `mhi_fw_load_handler()`'s split of `fw` for `sbl_size`.
#[must_use]
pub fn fbc_split(fw: &[u8], sbl_size: usize) -> FbcSplit {
    let second_elf = fw
        .get(sbl_size..)
        .is_some_and(|rest| rest.len() >= ELFMAG.len() && rest[..ELFMAG.len()] == ELFMAG);
    FbcSplit {
        sbl_len: sbl_size.min(fw.len()),
        amss_offset: if second_elf { sbl_size } else { 0 },
    }
}

/// The same for a `tme_supported_image` (cnss2: Peach and later): the BHIe
/// image always starts at `sbl_size`, whatever its first bytes are. `None`
/// for a file with nothing after the SBL.
#[must_use]
pub const fn fbc_split_tme(fw: &[u8], sbl_size: usize) -> Option<FbcSplit> {
    if fw.len() <= sbl_size {
        return None;
    }
    Some(FbcSplit {
        sbl_len: sbl_size,
        amss_offset: sbl_size,
    })
}

/// Segments of `seg_len` bytes an image of `len` bytes needs
/// (`DIV_ROUND_UP(alloc_size, seg_size)`), `None` for `seg_len == 0`.
#[must_use]
pub const fn bhie_segments(len: usize, seg_len: usize) -> Option<usize> {
    if seg_len == 0 {
        return None;
    }
    Some(len.div_ceil(seg_len))
}

/// The vector table's size in bytes for `n` segments (`TXVECSIZE`).
#[must_use]
pub const fn vector_bytes(n: usize) -> usize {
    n * VEC_ENTRY_SIZE
}

/// `mhi_firmware_copy_bhie()`'s table half (and `mhi_rddm_prepare()`'s):
/// one entry per segment, written to `vector` and published with
/// `sync_for_device`. Returns the table's size in bytes.
pub fn write_vector_table<D: DmaBuffer + ?Sized>(
    vector: &mut D,
    segments: &[Segment],
) -> Result<usize> {
    let need = vector_bytes(segments.len());
    if segments.is_empty() {
        return Err(Invalid::NoImage.into());
    }
    if vector.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: vector.len(),
        }
        .into());
    }
    if !vector.bus_addr().is_aligned(VEC_ENTRY_SIZE as u64) {
        return Err(Invalid::Misaligned {
            align: VEC_ENTRY_SIZE as u64,
        }
        .into());
    }
    for (i, s) in segments.iter().enumerate() {
        let e = BhiVecEntry {
            addr: s.addr.0,
            size: u64::from(s.len),
        };
        vector.write_bytes(i * VEC_ENTRY_SIZE, &e.to_bytes());
    }
    vector.sync_for_device(0, need);
    Ok(need)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use proptest::prelude::*;

    #[test]
    fn split_like_linux() {
        let mut fw = std::vec![0u8; 1000];
        assert_eq!(
            fbc_split(&fw, 512),
            FbcSplit {
                sbl_len: 512,
                amss_offset: 0
            }
        );
        fw[512..516].copy_from_slice(&ELFMAG);
        assert_eq!(
            fbc_split(&fw, 512),
            FbcSplit {
                sbl_len: 512,
                amss_offset: 512
            }
        );
        assert_eq!(
            fbc_split(&fw[..100], 512),
            FbcSplit {
                sbl_len: 100,
                amss_offset: 0
            }
        );
        // A TME image has no second magic to look for.
        let tme = [0u8; 700];
        assert_eq!(fbc_split(&tme, 512).amss_offset, 0);
        assert_eq!(
            fbc_split_tme(&tme, 512),
            Some(FbcSplit {
                sbl_len: 512,
                amss_offset: 512
            })
        );
        assert_eq!(fbc_split_tme(&tme[..512], 512), None);
        assert_eq!(bhie_segments(1025, 512), Some(3));
        assert_eq!(bhie_segments(1, 0), None);
    }

    #[test]
    fn table_bytes() {
        let mut v = HostDma::new([0u8; 64], BusAddr(0x1000));
        let segs = [
            Segment::new(BusAddr(0x2000), 512),
            Segment::new(BusAddr(0x3000), 7),
        ];
        assert_eq!(write_vector_table(&mut v, &segs).unwrap(), 32);
        assert_eq!(&v.bytes()[..8], &0x2000u64.to_le_bytes());
        assert_eq!(&v.bytes()[24..32], &7u64.to_le_bytes());
        let mut small = HostDma::new([0u8; 16], BusAddr(0x1000));
        assert!(write_vector_table(&mut small, &segs).is_err());
    }

    proptest! {
        #[test]
        fn split_bounds(len in 0usize..2000, sbl in 0usize..2000) {
            let fw = std::vec![0x7fu8; len];
            let s = fbc_split(&fw, sbl);
            prop_assert!(s.sbl_len <= len && s.sbl_len <= sbl);
            prop_assert!(s.amss_offset == 0 || s.amss_offset == sbl);
        }
    }
}
