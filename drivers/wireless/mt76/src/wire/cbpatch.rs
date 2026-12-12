//! MT7928's combo-chip MCU patch (`CBMCU_CODE_MT7935_1_1.bin`): a
//! little-endian `struct mt76_connac3_multi_header_v2_raw_format` (96
//! bytes) followed by `sec_num` `struct
//! mt76_connac3_multi_header_v2_sec_raw_format`s (64 bytes each).
//! Section 0 is the signature ("cert") section; `mt76_connac3_load_cb_patch()`
//! downloads the header from `global_desc_head` on, the section table and
//! section 0's bytes as one image, applies it (`CB_PATCH_FINISH_REQ`),
//! then downloads every other section at its `offset` and applies again.
//!
//! Linux checks the section count and section 0's type and trusts every
//! length and offset; [`CbPatch::parse`] checks each against the file, so
//! a truncated or hostile file is an [`FwError`].

use core::ops::Range;

use super::fw::{FwError, Text};

/// `sizeof(struct mt76_connac3_multi_header_v2_raw_format)`.
pub const CB_HDR_LEN: usize = 96;
/// `sizeof(struct mt76_connac3_multi_header_v2_sec_raw_format)`.
pub const CB_SEC_LEN: usize = 64;
/// `offsetof(.., global_desc_head)`: where the cert image starts.
pub const CB_GLOBAL_DESC: usize = 32;
/// `SEC_TYPE_SUBSYS_MASK`.
pub const SEC_TYPE_SUBSYS_MASK: u32 = 0x00ff_0000;
/// `SEC_TYPE_SUBSYS_CBMCU`.
pub const SEC_TYPE_SUBSYS_CBMCU: u32 = 1 << 16;
/// `SEC_TYPE_SUBSYS_SEC_MASK`.
pub const SEC_TYPE_SUBSYS_SEC_MASK: u32 = 0xffff;
/// `SEC_TYPE_SUBSYS_SEC_IMG_SIGN`: section 0 must be the signature.
pub const SEC_TYPE_SUBSYS_SEC_IMG_SIGN: u32 = 0x05;

const fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

/// A validated CBMCU patch.
#[derive(Debug, Clone, Copy)]
pub struct CbPatch<'a> {
    file: &'a [u8],
    /// `patch_ver` ("HW/SW Version").
    pub patch_ver: u32,
    /// `pack_time` ("Pack Time").
    pub pack_time: Text<'a>,
    /// `sec_num` (at least 2).
    pub sec_num: u32,
    cert_end: usize,
}

impl<'a> CbPatch<'a> {
    /// Parse `file`: at least two sections, the table inside the file,
    /// section 0 a `CBMCU` signature whose image (header from
    /// `global_desc_head`, table, its bytes) lies inside the file, and
    /// every other section's bytes inside it.
    pub fn parse(file: &'a [u8]) -> Result<Self, FwError> {
        if file.len() < CB_HDR_LEN {
            return Err(FwError::Truncated);
        }
        let sec_num = le32(file, 44);
        if sec_num < 2 {
            return Err(FwError::CbSections { count: sec_num });
        }
        let table = (sec_num as usize)
            .checked_mul(CB_SEC_LEN)
            .and_then(|t| t.checked_add(CB_HDR_LEN))
            .filter(|&end| end <= file.len())
            .ok_or(FwError::SectionBounds { index: 0 })?;
        let p = Self {
            file,
            patch_ver: le32(file, 28),
            pack_time: Text(&file[..20]),
            sec_num,
            cert_end: 0,
        };
        let ty = p.sec_type(0);
        if ty & SEC_TYPE_SUBSYS_MASK != SEC_TYPE_SUBSYS_CBMCU
            || ty & SEC_TYPE_SUBSYS_SEC_MASK != SEC_TYPE_SUBSYS_SEC_IMG_SIGN
        {
            return Err(FwError::SectionType { index: 0, ty });
        }
        // len = sizeof(hdr) - offsetof(global_desc_head) + sizeof(sec) *
        // sec_num + sects[0].size, from global_desc_head.
        let cert_end = table
            .checked_add(p.sec_size(0) as usize)
            .filter(|&end| end <= file.len())
            .ok_or(FwError::SectionBounds { index: 0 })?;
        let mut i = 1;
        while i < sec_num {
            let lo = p.sec_offset(i) as usize;
            lo.checked_add(p.sec_size(i) as usize)
                .filter(|&end| end <= file.len())
                .ok_or(FwError::SectionBounds { index: i })?;
            i += 1;
        }
        Ok(Self { cert_end, ..p })
    }

    fn sec_at(i: u32) -> usize {
        CB_HDR_LEN + i as usize * CB_SEC_LEN
    }
    /// Section `i`'s `type`.
    #[must_use]
    pub fn sec_type(&self, i: u32) -> u32 {
        le32(self.file, Self::sec_at(i))
    }
    fn sec_offset(&self, i: u32) -> u32 {
        le32(self.file, Self::sec_at(i) + 4)
    }
    fn sec_size(&self, i: u32) -> u32 {
        le32(self.file, Self::sec_at(i) + 8)
    }

    /// The signature image: from `global_desc_head` through section 0's
    /// bytes (which follow the table).
    #[must_use]
    pub const fn cert(&self) -> Range<usize> {
        CB_GLOBAL_DESC..self.cert_end
    }

    /// Section `i`'s bytes (`1 <= i < sec_num`).
    #[must_use]
    pub fn section(&self, i: u32) -> Range<usize> {
        let lo = self.sec_offset(i) as usize;
        lo..lo + self.sec_size(i) as usize
    }

    /// Sections `1..sec_num`, in order.
    pub fn sections(&self) -> impl Iterator<Item = Range<usize>> + '_ {
        (1..self.sec_num).map(|i| self.section(i))
    }

    /// The file.
    #[must_use]
    pub const fn file(&self) -> &'a [u8] {
        self.file
    }
}

/// A file builder for tests and models.
pub mod build {
    use super::{CB_HDR_LEN, CB_SEC_LEN, SEC_TYPE_SUBSYS_CBMCU, SEC_TYPE_SUBSYS_SEC_IMG_SIGN};

    /// The size of a CBMCU patch with a `cert`-byte signature and
    /// sections totalling `data` bytes (`sections` of them besides the
    /// signature).
    #[must_use]
    pub const fn cb_patch_len(sections: usize, cert: usize, data: usize) -> usize {
        CB_HDR_LEN + (sections + 1) * CB_SEC_LEN + cert + data
    }

    /// Write a CBMCU patch into `out` ([`cb_patch_len`] long): the
    /// signature right after the table, then each section.
    pub fn cb_patch(
        out: &mut [u8],
        pack_time: &[u8; 20],
        patch_ver: u32,
        cert: &[u8],
        sections: &[&[u8]],
    ) {
        let n = sections.len() + 1;
        out[..20].copy_from_slice(pack_time);
        out[28..32].copy_from_slice(&patch_ver.to_le_bytes());
        out[44..48].copy_from_slice(&(n as u32).to_le_bytes());
        let mut at = CB_HDR_LEN + n * CB_SEC_LEN;
        let parts = core::iter::once(cert).chain(sections.iter().copied());
        for (i, p) in parts.enumerate() {
            let s = CB_HDR_LEN + i * CB_SEC_LEN;
            let ty = if i == 0 {
                SEC_TYPE_SUBSYS_CBMCU | SEC_TYPE_SUBSYS_SEC_IMG_SIGN
            } else {
                SEC_TYPE_SUBSYS_CBMCU | 0x01
            };
            out[s..s + 4].copy_from_slice(&ty.to_le_bytes());
            out[s + 4..s + 8].copy_from_slice(&(at as u32).to_le_bytes());
            out[s + 8..s + 12].copy_from_slice(&(p.len() as u32).to_le_bytes());
            out[at..at + p.len()].copy_from_slice(p);
            at += p.len();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn file(cert: &[u8], secs: &[&[u8]]) -> Vec<u8> {
        let data = secs.iter().map(|s| s.len()).sum();
        let mut f = vec![0u8; build::cb_patch_len(secs.len(), cert.len(), data)];
        build::cb_patch(&mut f, b"20250101000000000000", 0x7935_0101, cert, secs);
        f
    }

    #[test]
    fn linux_checks_and_ours() {
        let f = file(&[1; 40], &[&[2; 100], &[3; 7]]);
        let p = CbPatch::parse(&f).unwrap();
        assert_eq!((p.sec_num, p.patch_ver), (3, 0x7935_0101));
        // The cert image: header from global_desc_head, three section
        // records, 40 bytes of signature.
        assert_eq!(p.cert(), 32..96 + 3 * 64 + 40);
        let secs: Vec<_> = p.sections().map(|r| f[r].to_vec()).collect();
        assert_eq!(secs, [vec![2; 100], vec![3; 7]]);
        // "Invalid section numbers": one section.
        let one = file(&[1; 4], &[]);
        assert_eq!(
            CbPatch::parse(&one).unwrap_err(),
            FwError::CbSections { count: 1 }
        );
        // "Invalid CBMCU firmware": section 0 not a signature.
        let mut bad = f.clone();
        bad[96] = 0x01;
        assert!(matches!(
            CbPatch::parse(&bad),
            Err(FwError::SectionType { index: 0, .. })
        ));
        // A section past the end (Linux would read past the file).
        assert_eq!(
            CbPatch::parse(&f[..f.len() - 1]).unwrap_err(),
            FwError::SectionBounds { index: 2 }
        );
        assert_eq!(CbPatch::parse(&f[..95]).unwrap_err(), FwError::Truncated);
    }

    proptest! {
        #[test]
        fn build_parse_round_trip(
            cert in proptest::collection::vec(any::<u8>(), 0..300),
            secs in proptest::collection::vec(proptest::collection::vec(any::<u8>(), 0..500), 1..5),
        ) {
            let refs: Vec<&[u8]> = secs.iter().map(Vec::as_slice).collect();
            let f = file(&cert, &refs);
            let p = CbPatch::parse(&f).unwrap();
            prop_assert_eq!(&f[p.cert()][p.cert().len() - cert.len()..], &cert[..]);
            let got: Vec<Vec<u8>> = p.sections().map(|r| f[r].to_vec()).collect();
            prop_assert_eq!(got, secs);
        }

        #[test]
        fn never_reads_outside(f in proptest::collection::vec(any::<u8>(), 0..600)) {
            if let Ok(p) = CbPatch::parse(&f) {
                prop_assert!(p.cert().end <= f.len());
                for r in p.sections() {
                    prop_assert!(r.end <= f.len());
                }
            }
        }
    }
}
