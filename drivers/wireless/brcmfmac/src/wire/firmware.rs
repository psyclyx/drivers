//! Firmware package, NVRAM and reverse TLVs.
//! linux: `fwpkg_utils.c` fwpkg_hdr_validation, fwpkg_parse_rtlvs,
//! `dhd_pcie.c` dhdpcie_bus_write_vars and dhdpcie_download_rtlv.
use crate::{Invalid, Result};
use hw::ByteSource;

/// RAM geometry override common to 4390 and 4394.
/// linux: `dhd_pcie.c` dhdpcie_dongle_attach. These chips report
/// incorrect sizes from the system memory banks.
pub const RAM_BASE: u32 = 0x002a_0000;
/// Size of the usable system RAM.
pub const RAM_BYTES: u32 = 3_276_800;
/// Firmware publishes the IPC shared structure pointer here.
pub const POINTER: u32 = RAM_BASE + RAM_BYTES - 4;
/// Required host entropy in bytes.
pub const ENTROPY: usize = 128;

/// Firmware and optional detached signature. The platform supplies
/// authorized bytes. No signature checks are done by this parser.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image<'a> {
    /// Embedded CPU firmware bytes.
    pub firmware: &'a [u8],
    /// ROM signature block, unchanged.
    pub signature: Option<&'a [u8]>,
}
impl<'a> Image<'a> {
    /// Parse a combined fullmac package, versions 0 and 1. A plain
    /// binary can be passed explicitly using the public fields.
    pub fn package(bytes: &'a [u8]) -> Result<Self> {
        let (mut units, header) = bytes.split_last_chunk::<20>().ok_or(Invalid::Firmware)?;
        if header.u32_at(4) > 1
            || header.u32_at(8) as usize != bytes.len() - 12
            || header.u32_at(12) != 0xdead_2bad
            || header.u32_at(16) != 0xfee1_dead
        {
            return Err(Invalid::Firmware.into());
        }
        let mut tags = [None; 3];
        while !units.is_empty() {
            let (rest, trailer) = units.split_last_chunk::<8>().ok_or(Invalid::Firmware)?;
            let n = trailer.u32_at(0) as usize;
            let index = trailer.u32_at(4).wrapping_sub(1) as usize;
            let tag = tags.get_mut(index).ok_or(Invalid::Firmware)?;
            if n == 0 || rest.len() < n || tag.is_some() {
                return Err(Invalid::Firmware.into());
            }
            let (rest, unit) = rest.split_at(rest.len() - n);
            *tag = Some(unit);
            units = rest;
        }
        Ok(Self {
            firmware: tags[0].ok_or(Invalid::Firmware)?,
            signature: tags[1],
        })
    }
}

/// One download. On a secure-boot device the ROM authenticates
/// `image.signature` before entering firmware. Supply fresh entropy
/// on each attempt and ensure these bytes stay private.
pub struct Download<'a> {
    /// Firmware and any signature.
    pub image: Image<'a>,
    /// Packed, NUL-terminated variables. See [`variables`].
    pub nvram: &'a [u8],
    /// 128 unmodified random bytes from the caller's CSPRNG.
    pub entropy: &'a [u8; ENTROPY],
}

/// Convert text NVRAM to the packed device format. Remove comments
/// and carriage returns and align the extra terminator to a dword.
/// Caller-supplied calibration and regulatory values are preserved.
/// linux: `bcmutils.c` process_nvram_vars and `dhd_pcie.c`
/// dhdpcie_download_nvram.
pub fn variables<'a>(text: &[u8], out: &'a mut [u8]) -> Result<&'a [u8]> {
    let mut len = 0;
    for line in text.split(|&b| b == b'\n' || b == 0) {
        let start = len;
        for &byte in line
            .iter()
            .take_while(|&&b| b != b'#')
            .filter(|&&b| b != b'\r')
        {
            *out.get_mut(len).ok_or(Invalid::Variables)? = byte;
            len += 1;
        }
        if len != start {
            *out.get_mut(len).ok_or(Invalid::Variables)? = 0;
            len += 1;
        }
    }
    if len == 0 {
        return Ok(&[]);
    }
    let end = len.next_multiple_of(4) + 4;
    out.get_mut(len..end).ok_or(Invalid::Variables)?.fill(0);
    Ok(&out[..end])
}

/// 16-bit length with complemented upper half.
pub const fn checked_length(len: u16) -> u32 {
    len as u32 | ((!len as u32) << 16)
}

fn rounded(len: usize) -> Result<u32> {
    if len > RAM_BYTES as usize {
        return Err(Invalid::Firmware.into());
    }
    Ok((len as u32).next_multiple_of(4))
}

/// Host-side layout calculated before the first TCM write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Packed NVRAM address.
    pub nvram: u32,
    /// Check word written at the top of RAM before release.
    pub token: u32,
    /// Seed reverse TLV value address.
    pub entropy: u32,
    /// Optional ROM authentication state.
    pub signed: Option<Signed>,
}

/// ROM authentication trailer. The ROM checks the signature.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Signed {
    /// Signature reverse TLV.
    pub(crate) signature: u32,
    /// Verification status reverse TLV.
    pub(crate) status: u32,
    /// Memory layout reverse TLV.
    pub(crate) map: u32,
    /// End-of-list marker.
    pub(crate) end: u32,
    firmware_len: u32,
    signature_len: u32,
}

/// Size of the ROM verification status structure.
pub const STATUS_LEN: u32 = 40;
/// ROM progress recorded while waiting for a signed download.
/// linux: `include/bootrommem.h` bl_verif_status and
/// `include/bcmerror.h` BL_E_*.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Verification {
    /// Zero can mean uninitialized. Only firmware publishing the IPC
    /// pointer permits normal startup.
    pub status: i32,
    /// ROM processing phase.
    pub stage: u16,
    /// Size of an unsuccessful allocation.
    pub failed_bytes: u16,
    /// Current live heap bytes.
    pub allocated: u32,
    /// Peak heap use.
    pub peak: u32,
    /// Cumulative heap allocation.
    pub total: u32,
    /// Cumulative bytes freed.
    pub freed: u32,
    /// Live allocations.
    pub allocations: u32,
    /// Peak number of live allocations.
    pub peak_allocations: u32,
    /// Largest single allocation.
    pub largest: u32,
    /// Number of allocation failures.
    pub failures: u32,
}
impl Verification {
    /// Decode a single little-endian status block.
    #[must_use]
    pub fn decode(bytes: &[u8; STATUS_LEN as usize]) -> Self {
        Self {
            status: bytes.u32_at(0).cast_signed(),
            stage: bytes.u16_at(4),
            failed_bytes: bytes.u16_at(6),
            allocated: bytes.u32_at(8),
            peak: bytes.u32_at(12),
            total: bytes.u32_at(16),
            freed: bytes.u32_at(20),
            allocations: bytes.u32_at(24),
            peak_allocations: bytes.u32_at(28),
            largest: bytes.u32_at(32),
            failures: bytes.u32_at(36),
        }
    }
    /// Bootloader error range, excluding BL_E_INPROGRESS,
    /// BL_E_CONTINUE and the BL_E_LAST sentinel.
    #[must_use]
    pub const fn rejected(self) -> bool {
        matches!(self.status,-5118..=-4103 | -4101..=-4097)
    }
}

/// ROM memory map size in bytes.
pub const MAP_LEN: u32 = 88;
// linux: Kbuild BL_HEAP_START_GAP_SIZE, BL_HEAP_SIZE.
const HEAP_GAP: u32 = 4096;
const HEAP_BYTES: u32 = 65536;
const fn heap(len: u32) -> u32 {
    RAM_BASE + len.next_multiple_of(4) + HEAP_GAP
}

impl Signed {
    /// Signature value address.
    pub const fn signature(self) -> u32 {
        self.signature
    }
    /// Verification status address.
    pub const fn status(self) -> u32 {
        self.status
    }
    /// Memory map address.
    pub const fn map(self) -> u32 {
        self.map
    }
    /// Inclusive lower bound of the reverse TLV list.
    pub const fn end(self) -> u32 {
        self.end
    }
    /// Serialize the eleven boot ROM memory regions. Leave ROM-owned
    /// regions clear. linux: `include/bootrommem.h` bl_mem_info and
    /// `dhd_pcie.c` dhdpcie_bus_write_fws_mem_info.
    pub fn encode(&self) -> [u8; MAP_LEN as usize] {
        let mut out = [0u8; MAP_LEN as usize];
        let mut set = |index: usize, start: u32, end: u32| {
            out[index * 8..index * 8 + 4].copy_from_slice(&start.to_le_bytes());
            out[index * 8 + 4..index * 8 + 8].copy_from_slice(&end.to_le_bytes());
        };
        set(4, self.status, self.status + STATUS_LEN);
        set(5, RAM_BASE, RAM_BASE + self.firmware_len);
        set(6, self.signature, self.signature + self.signature_len);
        set(
            7,
            heap(self.firmware_len),
            heap(self.firmware_len) + HEAP_BYTES,
        );
        out
    }
}

impl Download<'_> {
    /// Validate sizes and non-overlap, including the ROM's verification
    /// heap for signed images.
    pub fn layout(&self, secure: bool) -> Result<Layout> {
        let size = rounded(self.image.firmware.len())?;
        if size < 4 || self.image.firmware.len() < 4 {
            return Err(Invalid::Firmware.into());
        }
        let vars = rounded(self.nvram.len())?;
        let words = u16::try_from(vars / 4).map_err(|_| Invalid::Variables)?;
        if !self.nvram.is_empty() && !self.nvram.ends_with(&[0, 0]) {
            return Err(Invalid::Variables.into());
        }
        let nvram = POINTER - vars;
        let token = checked_length(words);
        let entropy = nvram - ENTROPY as u32 - 8;
        let signed = if secure {
            let len = rounded(self.image.signature.ok_or(Invalid::Firmware)?.len())?;
            if len == 0 || len > u32::from(u16::MAX) {
                return Err(Invalid::Firmware.into());
            }
            let signature = entropy - len - 8;
            let status = signature - STATUS_LEN - 8;
            let map = status - MAP_LEN - 8;
            let end = map - 8;
            if heap(size) + HEAP_BYTES > end {
                return Err(Invalid::Firmware.into());
            }
            Some(Signed {
                signature,
                status,
                map,
                end,
                firmware_len: self.image.firmware.len() as u32,
                signature_len: len,
            })
        } else {
            if RAM_BASE + size > entropy {
                return Err(Invalid::Firmware.into());
            }
            None
        };
        Ok(Layout {
            nvram,
            token,
            entropy,
            signed,
        })
    }
}
