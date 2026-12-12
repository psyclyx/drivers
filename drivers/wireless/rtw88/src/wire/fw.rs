//! The firmware file (Linux `fw.h` `struct rtw_fw_hdr` and
//! `struct rtw_fw_hdr_legacy`, `mac.c` `check_firmware_size()`,
//! `start_download_firmware()`, `download_firmware_legacy()`, `main.c`
//! `__update_firmware_info()`/`_legacy()`, `__update_firmware_feature()`).
//!
//! A 3081-CPU image is a 64-byte header followed by its data memory, its
//! instruction memory and, if `mem_usage` bit 4 says so, an extended
//! memory, each with an 8-byte checksum trailer; each is DDMA'd to the
//! address the header names, in 4 KiB parts through the reserved page. An
//! 8051-CPU image is a 32-byte header followed by code written through the
//! 4 KiB register window page by page. Parsing checks every length against
//! the file, so a [`FwImage`]'s parts always lie inside it.

use super::{le16, le32};
use crate::chip::Wcpu;

/// `FW_HDR_SIZE`.
pub const FW_HDR_SIZE: usize = 64;
/// `sizeof(struct rtw_fw_hdr_legacy)`.
pub const FW_HDR_LEGACY_SIZE: usize = 32;
/// `FW_HDR_CHKSUM_SIZE`: each memory's checksum trailer.
pub const FW_HDR_CHKSUM_SIZE: u32 = 8;
/// `download_firmware_to_mem()`'s `max_size`: one reserved-page part.
pub const DLFW_PART_SIZE: u32 = 0x1000;
/// `DLFW_PAGE_SIZE_LEGACY`: one 8051 page.
pub const DLFW_PAGE_SIZE_LEGACY: u32 = 0x1000;
/// `FW_FEATURE_SIG`: the header's feature word is meaningful.
pub const FW_FEATURE_SIG: u32 = 1 << 0;
/// `FW_FEATURE_LPS_C2H`.
pub const FW_FEATURE_LPS_C2H: u32 = 1 << 1;
/// `FW_FEATURE_LCLK`.
pub const FW_FEATURE_LCLK: u32 = 1 << 2;
/// `FW_FEATURE_PG`.
pub const FW_FEATURE_PG: u32 = 1 << 3;
/// `FW_FEATURE_TX_WAKE`: the firmware wakes for TX itself.
pub const FW_FEATURE_TX_WAKE: u32 = 1 << 4;

/// Why a file is not a firmware image for this CPU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwError {
    /// Shorter than its header.
    Truncated,
    /// `check_firmware_size()`: header + memories + trailers is not the file's size.
    SizeMismatch {
        /// What the header adds up to.
        expect: u64,
        /// The file's length.
        got: u64,
    },
}

impl core::fmt::Display for FwError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Truncated => f.write_str("shorter than its header"),
            Self::SizeMismatch { expect, got } => {
                write!(f, "header describes {expect} bytes, file has {got}")
            }
        }
    }
}

/// `fw->version`, `sub_version`, `sub_index`, `h2c_version`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub struct FwVersion {
    /// `version`.
    pub version: u16,
    /// `subversion` (`subversion1` legacy).
    pub sub_version: u8,
    /// `subindex` (`subversion2` legacy).
    pub sub_index: u8,
    /// `h2c_fmt_ver` (0 for legacy images).
    pub h2c_version: u16,
}

impl FwVersion {
    /// `RTW_FW_SUIT_VER_CODE()`.
    #[must_use]
    pub const fn code(&self) -> u32 {
        (self.version as u32) << 16 | (self.sub_version as u32) << 8 | self.sub_index as u32
    }
}

impl core::fmt::Display for FwVersion {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{}.{}.{}",
            self.version, self.sub_version, self.sub_index
        )
    }
}

/// Which on-chip memory a part goes to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mem {
    /// Data memory.
    Dmem,
    /// Instruction memory.
    Imem,
    /// Extended memory.
    Emem,
}

/// One memory of a 3081 image: where it is in the file and where it goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwPart {
    /// Which memory.
    pub mem: Mem,
    /// Offset in the file.
    pub offset: u32,
    /// Bytes, checksum trailer included.
    pub len: u32,
    /// The OCP destination (`*_addr & ~BIT(31)`).
    pub dst: u32,
}

/// A parsed image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwImage {
    /// The CPU it is for.
    pub wcpu: Wcpu,
    /// Its version.
    pub version: FwVersion,
    /// `fw->feature`: the header's feature word if `FW_FEATURE_SIG`, else 0.
    pub feature: u32,
    /// The 3081 memories in download order (DMEM, IMEM, EMEM); empty for 8051.
    parts: [Option<FwPart>; 3],
    /// The 8051 code: offset and length in the file.
    code: (u32, u32),
}

impl FwImage {
    /// Parse `file` as an image for `wcpu`.
    pub fn parse(file: &[u8], wcpu: Wcpu) -> Result<Self, FwError> {
        match wcpu {
            Wcpu::W3081 => Self::parse_3081(file),
            Wcpu::W8051 => Self::parse_legacy(file),
        }
    }

    fn parse_3081(file: &[u8]) -> Result<Self, FwError> {
        if file.len() < FW_HDR_SIZE {
            return Err(FwError::Truncated);
        }
        let dmem = le32(file, 0x24);
        let imem = le32(file, 0x30);
        let emem = if file[0x18] & (1 << 4) != 0 {
            le32(file, 0x34)
        } else {
            0
        };
        // linux: check_firmware_size(), in u64 so a hostile header cannot wrap.
        let ck = u64::from(FW_HDR_CHKSUM_SIZE);
        let d = u64::from(dmem) + ck;
        let i = u64::from(imem) + ck;
        let e = if emem != 0 { u64::from(emem) + ck } else { 0 };
        let expect = FW_HDR_SIZE as u64 + d + i + e;
        if expect != file.len() as u64 {
            return Err(FwError::SizeMismatch {
                expect,
                got: file.len() as u64,
            });
        }
        // Every length now fits u32: their sum is the file's length.
        let mut parts = [None; 3];
        let mut at = FW_HDR_SIZE as u32;
        parts[0] = Some(FwPart {
            mem: Mem::Dmem,
            offset: at,
            len: d as u32,
            dst: le32(file, 0x20) & !(1 << 31),
        });
        at += d as u32;
        parts[1] = Some(FwPart {
            mem: Mem::Imem,
            offset: at,
            len: i as u32,
            dst: le32(file, 0x3c) & !(1 << 31),
        });
        at += i as u32;
        if e != 0 {
            parts[2] = Some(FwPart {
                mem: Mem::Emem,
                offset: at,
                len: e as u32,
                dst: le32(file, 0x38) & !(1 << 31),
            });
        }
        let feature = le32(file, 0x0c);
        Ok(Self {
            wcpu: Wcpu::W3081,
            version: FwVersion {
                version: le16(file, 4),
                sub_version: file[6],
                sub_index: file[7],
                h2c_version: le16(file, 0x1c),
            },
            feature: if feature & FW_FEATURE_SIG != 0 {
                feature
            } else {
                0
            },
            parts,
            code: (0, 0),
        })
    }

    fn parse_legacy(file: &[u8]) -> Result<Self, FwError> {
        if file.len() < FW_HDR_LEGACY_SIZE {
            return Err(FwError::Truncated);
        }
        Ok(Self {
            wcpu: Wcpu::W8051,
            version: FwVersion {
                version: le16(file, 4),
                sub_version: file[6],
                sub_index: file[7],
                h2c_version: 0,
            },
            feature: 0,
            parts: [None; 3],
            code: (
                FW_HDR_LEGACY_SIZE as u32,
                (file.len() - FW_HDR_LEGACY_SIZE) as u32,
            ),
        })
    }

    /// The 3081 memories, in download order.
    pub fn parts(&self) -> impl Iterator<Item = FwPart> + '_ {
        self.parts.iter().flatten().copied()
    }

    /// The 8051 code (offset, length) in the file.
    #[must_use]
    pub const fn code(&self) -> (u32, u32) {
        self.code
    }

    /// Does the firmware have `feature` (`rtw_fw_feature_check()`)?
    #[must_use]
    pub const fn has(&self, feature: u32) -> bool {
        self.feature & feature == feature
    }
}

/// `download_firmware_to_mem()`'s loop: the `n`th part of `len` bytes is at
/// `n * DLFW_PART_SIZE` and `min(rest, DLFW_PART_SIZE)` long; `None` past the end.
#[inline]
#[must_use]
pub const fn chunk(len: u32, n: u32) -> Option<(u32, u32)> {
    let Some(at) = n.checked_mul(DLFW_PART_SIZE) else {
        return None;
    };
    if at >= len {
        return None;
    }
    let rest = len - at;
    Some((
        at,
        if rest < DLFW_PART_SIZE {
            rest
        } else {
            DLFW_PART_SIZE
        },
    ))
}

/// `download_firmware_legacy()`: `size >> 12` full pages and a
/// `size & 0xfff` remainder page.
#[inline]
#[must_use]
pub const fn legacy_pages(size: u32) -> (u32, u32) {
    (size / DLFW_PAGE_SIZE_LEGACY, size % DLFW_PAGE_SIZE_LEGACY)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::string::ToString;
    use std::vec;
    use std::vec::Vec;

    fn image(dmem: &[u8], imem: &[u8], emem: Option<&[u8]>, feature: u32) -> Vec<u8> {
        let mut h = [0u8; 64];
        h[4..6].copy_from_slice(&9u16.to_le_bytes());
        h[6] = 9;
        h[7] = 13;
        h[0x0c..0x10].copy_from_slice(&feature.to_le_bytes());
        h[0x18] = if emem.is_some() { 1 << 4 } else { 0 };
        h[0x1c..0x1e].copy_from_slice(&15u16.to_le_bytes());
        h[0x20..0x24].copy_from_slice(&0x8020_0000u32.to_le_bytes());
        h[0x24..0x28].copy_from_slice(&((dmem.len() - 8) as u32).to_le_bytes());
        h[0x30..0x34].copy_from_slice(&((imem.len() - 8) as u32).to_le_bytes());
        if let Some(e) = emem {
            h[0x34..0x38].copy_from_slice(&((e.len() - 8) as u32).to_le_bytes());
            h[0x38..0x3c].copy_from_slice(&0x8010_0000u32.to_le_bytes());
        }
        h[0x3c..0x40].copy_from_slice(&0x8003_0000u32.to_le_bytes());
        let mut v = h.to_vec();
        v.extend_from_slice(dmem);
        v.extend_from_slice(imem);
        if let Some(e) = emem {
            v.extend_from_slice(e);
        }
        v
    }

    #[test]
    fn parses_a_3081_image() {
        let f = image(
            &[1; 100],
            &[2; 5000],
            Some(&[3; 20]),
            FW_FEATURE_SIG | FW_FEATURE_TX_WAKE,
        );
        let img = FwImage::parse(&f, Wcpu::W3081).unwrap();
        assert_eq!(img.version.to_string(), "9.9.13");
        assert_eq!(img.version.h2c_version, 15);
        assert!(img.has(FW_FEATURE_TX_WAKE));
        let p: Vec<_> = img.parts().collect();
        assert_eq!(p.len(), 3);
        assert_eq!((p[0].offset, p[0].len, p[0].dst), (64, 100, 0x20_0000));
        assert_eq!((p[1].offset, p[1].len, p[1].dst), (164, 5000, 0x3_0000));
        assert_eq!((p[2].offset, p[2].len, p[2].dst), (5164, 20, 0x10_0000));
        let unsigned = image(&[1; 100], &[2; 5000], None, FW_FEATURE_TX_WAKE);
        let img = FwImage::parse(&unsigned, Wcpu::W3081).unwrap();
        assert_eq!(img.feature, 0);
        assert_eq!(img.parts().count(), 2);
        assert_eq!(
            FwImage::parse(&unsigned[..unsigned.len() - 1], Wcpu::W3081),
            Err(FwError::SizeMismatch {
                expect: 5164,
                got: 5163
            })
        );
        assert_eq!(
            FwImage::parse(&[0; 10], Wcpu::W3081),
            Err(FwError::Truncated)
        );
    }

    #[test]
    fn parses_a_legacy_image() {
        let mut f = vec![0u8; 32 + 9000];
        f[4] = 48;
        f[6] = 1;
        f[7] = 2;
        let img = FwImage::parse(&f, Wcpu::W8051).unwrap();
        assert_eq!(img.version.to_string(), "48.1.2");
        assert_eq!(img.code(), (32, 9000));
        assert_eq!(legacy_pages(9000), (2, 808));
    }

    proptest! {
        #[test]
        fn parse_is_total_and_bounded(bytes in proptest::collection::vec(any::<u8>(), 0..300), w: bool) {
            let wcpu = if w { Wcpu::W3081 } else { Wcpu::W8051 };
            if let Ok(img) = FwImage::parse(&bytes, wcpu) {
                for p in img.parts() {
                    prop_assert!(u64::from(p.offset) + u64::from(p.len) <= bytes.len() as u64);
                }
                let (o, l) = img.code();
                prop_assert!(o as usize + l as usize <= bytes.len());
            }
        }

        #[test]
        fn chunks_cover_the_part(len in 0u32..0x2_0000) {
            let mut n = 0;
            let mut covered = 0u32;
            while let Some((at, l)) = chunk(len, n) {
                prop_assert_eq!(at, covered);
                prop_assert!(l > 0 && l <= DLFW_PART_SIZE);
                covered += l;
                n += 1;
            }
            prop_assert_eq!(covered, len);
        }
    }
}
