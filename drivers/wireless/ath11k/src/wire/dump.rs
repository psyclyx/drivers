//! The firmware crash dump file (`coredump.h`): `struct
//! ath11k_dump_file_data` followed by `struct ath11k_tlv_dump_data`
//! sections (paging image, RDDM, remote memory, ...), which
//! `ath11k_pci_coredump_download()` assembles and devcoredump hands to
//! user space. Here the caller assembles the file in its own memory from
//! the regions it collected; this module writes the headers and reads a
//! finished file back.

/// `df_magic`.
pub const MAGIC: &[u8; 14] = b"ATH11K-FW-DUMP";
/// `ATH11K_FW_CRASH_DUMP_V2`.
pub const VERSION: u32 = 2;
/// `sizeof(struct ath11k_dump_file_data)`.
pub const FILE_HDR_LEN: usize = 16 + 5 * 4 + 16 + 8 + 8 + 128;
/// `COREDUMP_TLV_HDR_SIZE`.
pub const TLV_HDR_LEN: usize = 8;

/// `enum ath11k_fw_crash_dump_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Section {
    /// `FW_CRASH_DUMP_PAGING_DATA`: the firmware image as loaded (BHIe segments).
    Paging = 0,
    /// `FW_CRASH_DUMP_RDDM_DATA`: what the device uploaded in RDDM.
    Rddm = 1,
    /// `FW_CRASH_DUMP_REMOTE_MEM_DATA`: host memory given to the firmware.
    RemoteMem = 2,
    /// `FW_CRASH_DUMP_PAGEABLE_DATA`.
    Pageable = 3,
    /// `FW_CRASH_DUMP_M3_DUMP`.
    M3 = 4,
}

impl Section {
    /// From the wire.
    #[must_use]
    pub const fn from_u32(v: u32) -> Option<Self> {
        Some(match v {
            0 => Self::Paging,
            1 => Self::Rddm,
            2 => Self::RemoteMem,
            3 => Self::Pageable,
            4 => Self::M3,
            _ => return None,
        })
    }
}

/// The identifying fields of the file header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FileHeader {
    /// `len`: the whole file.
    pub len: u32,
    /// `chip_id`: the PCI device id.
    pub chip_id: u32,
    /// `qrtr_id`: the WLFW service instance.
    pub qrtr_id: u32,
    /// `bus_id`: the PCI domain.
    pub bus_id: u32,
    /// `guid`.
    pub guid: [u8; 16],
    /// `tv_sec`.
    pub tv_sec: u64,
    /// `tv_nsec`.
    pub tv_nsec: u64,
}

/// Why a dump did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DumpError {
    /// Shorter than the file header, or `len` disagrees.
    Short,
    /// Not `ATH11K-FW-DUMP` version 2.
    Magic,
    /// A section header or body runs past the end.
    Section {
        /// Byte offset of the section.
        at: usize,
    },
}

impl core::fmt::Display for DumpError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::Short => f.write_str("crash dump shorter than its header"),
            Self::Magic => f.write_str("not an ATH11K-FW-DUMP v2 file"),
            Self::Section { at } => write!(f, "crash dump section at byte {at} overruns"),
        }
    }
}

impl FileHeader {
    /// Encode.
    #[must_use]
    pub fn encode(&self) -> [u8; FILE_HDR_LEN] {
        let mut b = [0; FILE_HDR_LEN];
        b[..MAGIC.len()].copy_from_slice(MAGIC);
        let words = [self.len, VERSION, self.chip_id, self.qrtr_id, self.bus_id];
        for (i, v) in words.iter().enumerate() {
            b[16 + 4 * i..20 + 4 * i].copy_from_slice(&v.to_le_bytes());
        }
        b[36..52].copy_from_slice(&self.guid);
        b[52..60].copy_from_slice(&self.tv_sec.to_le_bytes());
        b[60..68].copy_from_slice(&self.tv_nsec.to_le_bytes());
        b
    }

    /// Decode and check magic, version and length.
    pub fn decode(b: &[u8]) -> Result<Self, DumpError> {
        if b.len() < FILE_HDR_LEN {
            return Err(DumpError::Short);
        }
        if &b[..MAGIC.len()] != MAGIC || b[MAGIC.len()..16].iter().any(|&c| c != 0) {
            return Err(DumpError::Magic);
        }
        let w = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        if w(20) != VERSION {
            return Err(DumpError::Magic);
        }
        let mut guid = [0; 16];
        guid.copy_from_slice(&b[36..52]);
        let q = |o: usize| u64::from(w(o)) | u64::from(w(o + 4)) << 32;
        let h = Self {
            len: w(16),
            chip_id: w(24),
            qrtr_id: w(28),
            bus_id: w(32),
            guid,
            tv_sec: q(52),
            tv_nsec: q(60),
        };
        if (h.len as usize) < FILE_HDR_LEN || h.len as usize > b.len() {
            return Err(DumpError::Short);
        }
        Ok(h)
    }
}

/// A section header (`struct ath11k_tlv_dump_data` without the data).
#[must_use]
pub fn section_header(s: Section, len: u32) -> [u8; TLV_HDR_LEN] {
    let mut b = [0; TLV_HDR_LEN];
    b[..4].copy_from_slice(&(s as u32).to_le_bytes());
    b[4..].copy_from_slice(&len.to_le_bytes());
    b
}

/// The file size for sections of `lens` bytes (`ath11k_pci_coredump_calculate_size()`).
#[must_use]
pub fn file_len(lens: &[u32]) -> usize {
    let body: usize = lens
        .iter()
        .filter(|&&l| l != 0)
        .map(|&l| TLV_HDR_LEN + l as usize)
        .sum();
    if body == 0 { 0 } else { FILE_HDR_LEN + body }
}

/// Walk a dump's sections: `(type, bytes)`; unknown types come back as
/// `None` so a newer file still walks.
pub fn sections(file: &[u8]) -> impl Iterator<Item = Result<(Option<Section>, &[u8]), DumpError>> {
    let end = FileHeader::decode(file).map_or(0, |h| h.len as usize);
    let mut at = FILE_HDR_LEN.min(end);
    let mut failed = false;
    core::iter::from_fn(move || {
        if failed || at >= end {
            return None;
        }
        if end - at < TLV_HDR_LEN {
            failed = true;
            return Some(Err(DumpError::Section { at }));
        }
        let w = |o: usize| u32::from_le_bytes([file[o], file[o + 1], file[o + 2], file[o + 3]]);
        let (ty, len) = (w(at), w(at + 4) as usize);
        let body = at + TLV_HDR_LEN;
        if end - body < len {
            failed = true;
            return Some(Err(DumpError::Section { at }));
        }
        at = body + len;
        Some(Ok((Section::from_u32(ty), &file[body..body + len])))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    #[test]
    fn header_size_matches_linux() {
        // char[16] + 5 * __le32 + guid_t + 2 * __le64 + u8[128]
        assert_eq!(FILE_HDR_LEN, 196);
    }

    proptest! {
        #[test]
        fn assemble_and_walk(secs in proptest::collection::vec((0u32..5, proptest::collection::vec(any::<u8>(), 1..40)), 1..5)) {
            let lens: Vec<u32> = secs.iter().map(|(_, b)| b.len() as u32).collect();
            let total = file_len(&lens);
            let mut file = FileHeader { len: total as u32, chip_id: 0x1101, qrtr_id: 1, bus_id: 0, guid: [7; 16], tv_sec: 5, tv_nsec: 6 }.encode().to_vec();
            for (t, b) in &secs {
                file.extend_from_slice(&section_header(Section::from_u32(*t).unwrap(), b.len() as u32));
                file.extend_from_slice(b);
            }
            prop_assert_eq!(file.len(), total);
            let got: Vec<_> = sections(&file).collect::<Result<_, _>>().unwrap();
            prop_assert_eq!(got.len(), secs.len());
            for ((t, b), (gt, gb)) in secs.iter().zip(got) {
                prop_assert_eq!(gt, Section::from_u32(*t));
                prop_assert_eq!(gb, b.as_slice());
            }
        }
        #[test]
        fn walk_never_panics(b in proptest::collection::vec(any::<u8>(), 0..300)) {
            for s in sections(&b) { if s.is_err() { break } }
        }
    }
}
