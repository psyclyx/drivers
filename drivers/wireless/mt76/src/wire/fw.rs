//! The two firmware file formats a connac2 chip boots from
//! (`mt76_connac_mcu.h`, `mt76_connac_mcu.c`), as pure codecs over the
//! caller's bytes, and the download plans Linux derives from them.
//!
//! * The **ROM patch** (`WIFI_MT7961_patch_mcu_1_2_hdr.bin`) starts with a
//!   big-endian [`PatchHeader`] (`struct mt76_connac2_patch_hdr`, 96 bytes)
//!   followed by `n_region` [`PatchSection`]s (`struct
//!   mt76_connac2_patch_sec`, 64 bytes); each section names a target
//!   address, a length, the offset of its bytes in the file and how they
//!   are encrypted. `mt76_connac2_load_patch()`.
//! * The **RAM code** (`WIFI_RAM_CODE_MT7961_1.bin`) ends with a
//!   little-endian [`RamTrailer`] (`struct mt76_connac2_fw_trailer`, 36
//!   bytes), preceded by `n_region` [`RamRegion`]s (`struct
//!   mt76_connac2_fw_region`, 40 bytes); the regions' bytes are laid out
//!   from the start of the file in region order.
//!   `mt76_connac2_load_ram()`, `mt76_connac_mcu_send_ram_firmware()`.
//!
//! Linux trusts the offsets in both; these decoders check every section
//! and region against the file's length, so a truncated or hostile file
//! is an [`FwError`], never an out-of-bounds read.

use core::fmt;
use core::ops::Range;

/// `sizeof(struct mt76_connac2_patch_hdr)`.
pub const PATCH_HDR_LEN: usize = 96;
/// `sizeof(struct mt76_connac2_patch_sec)`.
pub const PATCH_SEC_LEN: usize = 64;
/// `sizeof(struct mt76_connac2_fw_trailer)`.
pub const RAM_TRAILER_LEN: usize = 36;
/// `sizeof(struct mt76_connac2_fw_region)`.
pub const RAM_REGION_LEN: usize = 40;
/// `__mt76_mcu_send_firmware()`'s chunk on PCIe (`max_len`, 2048 on SDIO).
pub const SCATTER_CHUNK: usize = 4096;
/// `MCU_PATCH_ADDRESS`.
pub const MCU_PATCH_ADDRESS: u32 = 0x20_0000;

/// `PATCH_SEC_TYPE_MASK`.
pub const PATCH_SEC_TYPE_MASK: u32 = 0xffff;
/// `PATCH_SEC_TYPE_INFO`.
pub const PATCH_SEC_TYPE_INFO: u32 = 0x2;
/// `PATCH_SEC_NOT_SUPPORT`.
pub const PATCH_SEC_NOT_SUPPORT: u32 = u32::MAX;
/// `PATCH_SEC_ENC_TYPE_MASK` (bits 31:24 of `sec_key_idx`).
pub const PATCH_SEC_ENC_TYPE_SHIFT: u32 = 24;
/// `PATCH_SEC_ENC_TYPE_PLAIN`.
pub const PATCH_SEC_ENC_TYPE_PLAIN: u8 = 0x00;
/// `PATCH_SEC_ENC_TYPE_AES`.
pub const PATCH_SEC_ENC_TYPE_AES: u8 = 0x01;
/// `PATCH_SEC_ENC_TYPE_SCRAMBLE`.
pub const PATCH_SEC_ENC_TYPE_SCRAMBLE: u8 = 0x02;
/// `PATCH_SEC_ENC_AES_KEY_MASK`.
pub const PATCH_SEC_ENC_AES_KEY_MASK: u32 = 0xff;

/// `FW_FEATURE_*` (a RAM region's `feature_set`).
pub mod feature {
    /// `FW_FEATURE_SET_ENCRYPT`.
    pub const SET_ENCRYPT: u8 = 1 << 0;
    /// `FW_FEATURE_SET_KEY_IDX` (bits 2:1).
    pub const SET_KEY_IDX_SHIFT: u8 = 1;
    /// `FW_FEATURE_ENCRY_MODE`.
    pub const ENCRY_MODE: u8 = 1 << 4;
    /// `FW_FEATURE_OVERRIDE_ADDR`: the region's address is the start
    /// address.
    pub const OVERRIDE_ADDR: u8 = 1 << 5;
    /// `FW_FEATURE_NON_DL`: not downloaded (its bytes are skipped).
    pub const NON_DL: u8 = 1 << 6;
}

/// `DL_MODE_*`: the `mode` word of a download request.
pub mod dl_mode {
    /// `DL_MODE_ENCRYPT`.
    pub const ENCRYPT: u32 = 1 << 0;
    /// `DL_MODE_KEY_IDX` (bits 2:1).
    pub const KEY_IDX_SHIFT: u32 = 1;
    /// `DL_MODE_KEY_IDX` as a mask.
    pub const KEY_IDX: u32 = 0b11 << 1;
    /// `DL_MODE_RESET_SEC_IV`.
    pub const RESET_SEC_IV: u32 = 1 << 3;
    /// `DL_MODE_WORKING_PDA_CR4`: for the WA processor.
    pub const WORKING_PDA_CR4: u32 = 1 << 4;
    /// `DL_MODE_VALID_RAM_ENTRY`.
    pub const VALID_RAM_ENTRY: u32 = 1 << 5;
    /// `DL_CONFIG_ENCRY_MODE_SEL`.
    pub const ENCRY_MODE_SEL: u32 = 1 << 6;
    /// `DL_MODE_NEED_RSP`: answer every download request.
    pub const NEED_RSP: u32 = 1 << 31;
}

/// `FW_START_*`: the `option` word of `FW_START_REQ`.
pub mod start {
    /// `FW_START_OVERRIDE`: start at the given address.
    pub const OVERRIDE: u32 = 1 << 0;
    /// `FW_START_WORKING_PDA_CR4`.
    pub const WORKING_PDA_CR4: u32 = 1 << 2;
    /// `FW_START_WORKING_PDA_DSP`.
    pub const WORKING_PDA_DSP: u32 = 1 << 3;
}

/// Why a firmware file does not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwError {
    /// Shorter than its header or trailer ("Invalid firmware").
    Truncated,
    /// A patch section whose type is not `PATCH_SEC_TYPE_INFO`.
    SectionType {
        /// The section.
        index: u32,
        /// Its `type`.
        ty: u32,
    },
    /// A patch section header or its bytes lie outside the file.
    SectionBounds {
        /// The section.
        index: u32,
    },
    /// A RAM region table or a region's bytes lie outside the file.
    RegionBounds {
        /// The region.
        index: u32,
    },
    /// A CBMCU patch with fewer than two sections ("Invalid section
    /// numbers").
    CbSections {
        /// Its `sec_num`.
        count: u32,
    },
}

impl fmt::Display for FwError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated => f.write_str("shorter than its header"),
            Self::SectionType { index, ty } => {
                write!(f, "patch section {index} has type {ty:#x}")
            }
            Self::SectionBounds { index } => write!(f, "patch section {index} outside the file"),
            Self::RegionBounds { index } => write!(f, "RAM region {index} outside the file"),
            Self::CbSections { count } => write!(f, "CBMCU patch with {count} sections"),
        }
    }
}

const fn be32(b: &[u8], o: usize) -> u32 {
    u32::from_be_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
const fn le32(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

/// Text fields (dates, versions) without their NUL padding.
#[must_use]
pub fn text(b: &[u8]) -> &[u8] {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..end]
}

/// A byte string printed as ASCII, non-printables as `.`.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Text<'a>(pub &'a [u8]);

impl fmt::Display for Text<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for &c in text(self.0) {
            let c = if c.is_ascii_graphic() || c == b' ' {
                c
            } else {
                b'.'
            };
            fmt::Write::write_char(f, c as char)?;
        }
        Ok(())
    }
}

impl fmt::Debug for Text<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "\"{self}\"")
    }
}

// ---------------------------------------------------------------------
// ROM patch
// ---------------------------------------------------------------------

/// `struct mt76_connac2_patch_hdr` (big-endian).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PatchHeader<'a> {
    /// `build_date[16]`.
    pub build_date: Text<'a>,
    /// `platform[4]`.
    pub platform: Text<'a>,
    /// `hw_sw_ver`.
    pub hw_sw_ver: u32,
    /// `patch_ver`.
    pub patch_ver: u32,
    /// `checksum`.
    pub checksum: u16,
    /// `desc.patch_ver`.
    pub desc_patch_ver: u32,
    /// `desc.subsys`.
    pub subsys: u32,
    /// `desc.feature`.
    pub feature: u32,
    /// `desc.n_region`: the number of sections.
    pub n_region: u32,
    /// `desc.crc`.
    pub crc: u32,
}

impl<'a> PatchHeader<'a> {
    /// Decode the header at the start of `b`.
    pub fn decode(b: &'a [u8]) -> Result<Self, FwError> {
        if b.len() < PATCH_HDR_LEN {
            return Err(FwError::Truncated);
        }
        Ok(Self {
            build_date: Text(&b[0..16]),
            platform: Text(&b[16..20]),
            hw_sw_ver: be32(b, 20),
            patch_ver: be32(b, 24),
            checksum: u16::from_be_bytes([b[28], b[29]]),
            desc_patch_ver: be32(b, 32),
            subsys: be32(b, 36),
            feature: be32(b, 40),
            n_region: be32(b, 44),
            crc: be32(b, 48),
        })
    }
}

/// `struct mt76_connac2_patch_sec` (big-endian), the `info` arm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PatchSection {
    /// `type`.
    pub ty: u32,
    /// `offs`: where the section's bytes start in the file.
    pub offs: u32,
    /// `size`.
    pub size: u32,
    /// `info.addr`: the download target.
    pub addr: u32,
    /// `info.len`: bytes to download.
    pub len: u32,
    /// `info.sec_key_idx`: the encryption word.
    pub sec_key_idx: u32,
    /// `info.align_len`.
    pub align_len: u32,
}

impl PatchSection {
    /// Decode a section from its 64 bytes.
    #[must_use]
    pub const fn decode(b: &[u8; PATCH_SEC_LEN]) -> Self {
        Self {
            ty: be32(b, 0),
            offs: be32(b, 4),
            size: be32(b, 8),
            addr: be32(b, 12),
            len: be32(b, 16),
            sec_key_idx: be32(b, 20),
            align_len: be32(b, 24),
        }
    }
    /// Encode (for tests and models that build patch files).
    #[must_use]
    pub const fn encode(&self) -> [u8; PATCH_SEC_LEN] {
        let mut b = [0u8; PATCH_SEC_LEN];
        let words = [
            self.ty,
            self.offs,
            self.size,
            self.addr,
            self.len,
            self.sec_key_idx,
            self.align_len,
        ];
        let mut i = 0;
        while i < words.len() {
            let w = words[i].to_be_bytes();
            b[4 * i] = w[0];
            b[4 * i + 1] = w[1];
            b[4 * i + 2] = w[2];
            b[4 * i + 3] = w[3];
            i += 1;
        }
        b
    }
}

/// The `mode` of a patch section's download request, from its
/// `sec_key_idx` (`mt76_connac2_get_data_mode()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataMode {
    /// The `DL_MODE_*` word.
    pub mode: u32,
    /// An encryption type Linux does not know ("Encryption type not
    /// support!": Linux logs it and downloads with `NEED_RSP` alone).
    pub unknown: Option<u8>,
}

/// `mt76_connac2_get_data_mode()`: `connac2` is true for the chips Linux
/// calls `is_connac2()`/`is_connac3()`; others always download in plain
/// mode.
#[must_use]
pub const fn patch_data_mode(connac2: bool, info: u32) -> DataMode {
    let mut mode = dl_mode::NEED_RSP;
    if !connac2 || info == PATCH_SEC_NOT_SUPPORT {
        return DataMode {
            mode,
            unknown: None,
        };
    }
    let mut unknown = None;
    match (info >> PATCH_SEC_ENC_TYPE_SHIFT) as u8 {
        PATCH_SEC_ENC_TYPE_PLAIN => {}
        PATCH_SEC_ENC_TYPE_AES => {
            mode |= dl_mode::ENCRYPT;
            mode |=
                ((info & PATCH_SEC_ENC_AES_KEY_MASK) << dl_mode::KEY_IDX_SHIFT) & dl_mode::KEY_IDX;
            mode |= dl_mode::RESET_SEC_IV;
        }
        PATCH_SEC_ENC_TYPE_SCRAMBLE => {
            mode |= dl_mode::ENCRYPT | dl_mode::ENCRY_MODE_SEL | dl_mode::RESET_SEC_IV;
        }
        t => unknown = Some(t),
    }
    DataMode { mode, unknown }
}

/// One step of a patch download: a download request for `addr`/`len`
/// with `mode`, then `FW_SCATTER` of `data` (a range of the file).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Download {
    /// The section or region index.
    pub index: u32,
    /// The target address.
    pub addr: u32,
    /// Bytes to download.
    pub len: u32,
    /// The `DL_MODE_*` word.
    pub mode: u32,
    /// Where the bytes are in the file.
    pub data: Range<usize>,
    /// An encryption type Linux does not know (patch sections only).
    pub unknown_encryption: Option<u8>,
}

/// A validated ROM patch: the header and an iterator over its sections'
/// downloads (`mt76_connac2_load_patch()`'s loop).
#[derive(Debug, Clone, Copy)]
pub struct Patch<'a> {
    file: &'a [u8],
    /// The header.
    pub header: PatchHeader<'a>,
    connac2: bool,
}

impl<'a> Patch<'a> {
    /// Parse `file`, checking every section's type and bounds up front so
    /// a download never starts on a file that would fail half way.
    /// `connac2` selects the encryption rules
    /// ([`patch_data_mode`]).
    pub fn parse(file: &'a [u8], connac2: bool) -> Result<Self, FwError> {
        let header = PatchHeader::decode(file)?;
        let p = Self {
            file,
            header,
            connac2,
        };
        for i in 0..header.n_region {
            p.section(i)?;
        }
        Ok(p)
    }

    /// Section `i`, checked.
    pub fn section(&self, i: u32) -> Result<Download, FwError> {
        let bounds = FwError::SectionBounds { index: i };
        let at = (i as usize)
            .checked_mul(PATCH_SEC_LEN)
            .and_then(|o| o.checked_add(PATCH_HDR_LEN))
            .ok_or(bounds)?;
        let raw: &[u8; PATCH_SEC_LEN] = self
            .file
            .get(at..at.checked_add(PATCH_SEC_LEN).ok_or(bounds)?)
            .and_then(|s| s.try_into().ok())
            .ok_or(bounds)?;
        let s = PatchSection::decode(raw);
        if s.ty & PATCH_SEC_TYPE_MASK != PATCH_SEC_TYPE_INFO {
            return Err(FwError::SectionType { index: i, ty: s.ty });
        }
        let start = s.offs as usize;
        let end = start.checked_add(s.len as usize).ok_or(bounds)?;
        if end > self.file.len() {
            return Err(bounds);
        }
        let m = patch_data_mode(self.connac2, s.sec_key_idx);
        Ok(Download {
            index: i,
            addr: s.addr,
            len: s.len,
            mode: m.mode,
            data: start..end,
            unknown_encryption: m.unknown,
        })
    }

    /// Every section's download, in order.
    pub fn downloads(&self) -> impl Iterator<Item = Download> + '_ {
        (0..self.header.n_region).filter_map(|i| self.section(i).ok())
    }

    /// The file.
    #[must_use]
    pub const fn file(&self) -> &'a [u8] {
        self.file
    }
}

// ---------------------------------------------------------------------
// RAM code
// ---------------------------------------------------------------------

/// `struct mt76_connac2_fw_trailer` (little-endian), at the end of the
/// file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RamTrailer<'a> {
    /// `chip_id`.
    pub chip_id: u8,
    /// `eco_code`.
    pub eco_code: u8,
    /// `n_region`.
    pub n_region: u8,
    /// `format_ver`.
    pub format_ver: u8,
    /// `format_flag`.
    pub format_flag: u8,
    /// `fw_ver[10]` ("WM Firmware Version: %.10s").
    pub fw_ver: Text<'a>,
    /// `build_date[15]`.
    pub build_date: Text<'a>,
    /// `crc`.
    pub crc: u32,
}

impl<'a> RamTrailer<'a> {
    /// Decode the trailer at the end of `file`.
    pub fn decode(file: &'a [u8]) -> Result<Self, FwError> {
        let at = file
            .len()
            .checked_sub(RAM_TRAILER_LEN)
            .ok_or(FwError::Truncated)?;
        let b = &file[at..];
        Ok(Self {
            chip_id: b[0],
            eco_code: b[1],
            n_region: b[2],
            format_ver: b[3],
            format_flag: b[4],
            fw_ver: Text(&b[7..17]),
            build_date: Text(&b[17..32]),
            crc: le32(b, 32),
        })
    }
}

/// `struct mt76_connac2_fw_region` (little-endian).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RamRegion {
    /// `decomp_crc`.
    pub decomp_crc: u32,
    /// `decomp_len`.
    pub decomp_len: u32,
    /// `decomp_blk_sz`.
    pub decomp_blk_sz: u32,
    /// `addr`: the download target.
    pub addr: u32,
    /// `len`: bytes (also how far the file offset advances).
    pub len: u32,
    /// `feature_set` ([`feature`]).
    pub feature_set: u8,
    /// `type`.
    pub ty: u8,
}

impl RamRegion {
    /// Decode a region from its 40 bytes.
    #[must_use]
    pub const fn decode(b: &[u8; RAM_REGION_LEN]) -> Self {
        Self {
            decomp_crc: le32(b, 0),
            decomp_len: le32(b, 4),
            decomp_blk_sz: le32(b, 8),
            addr: le32(b, 16),
            len: le32(b, 20),
            feature_set: b[24],
            ty: b[25],
        }
    }
    /// Encode (for tests and models that build firmware files).
    #[must_use]
    pub fn encode(&self) -> [u8; RAM_REGION_LEN] {
        let mut b = [0u8; RAM_REGION_LEN];
        let put = |b: &mut [u8; RAM_REGION_LEN], o: usize, v: u32| {
            let w = v.to_le_bytes();
            b[o] = w[0];
            b[o + 1] = w[1];
            b[o + 2] = w[2];
            b[o + 3] = w[3];
        };
        put(&mut b, 0, self.decomp_crc);
        put(&mut b, 4, self.decomp_len);
        put(&mut b, 8, self.decomp_blk_sz);
        put(&mut b, 16, self.addr);
        put(&mut b, 20, self.len);
        b[24] = self.feature_set;
        b[25] = self.ty;
        b
    }
}

/// `mt76_connac_mcu_gen_dl_mode()`: the download mode of a RAM region
/// with `feature_set`, for the WA processor when `wa`. `connac2` is
/// Linux's `is_connac2() || is_connac3()` (the `ENCRY_MODE` bit).
#[must_use]
pub const fn ram_dl_mode(connac2: bool, feature_set: u8, wa: bool) -> u32 {
    let mut m = 0;
    if feature_set & feature::SET_ENCRYPT != 0 {
        m |= dl_mode::ENCRYPT | dl_mode::RESET_SEC_IV;
    }
    if connac2 && feature_set & feature::ENCRY_MODE != 0 {
        m |= dl_mode::ENCRY_MODE_SEL;
    }
    m |= (((feature_set >> feature::SET_KEY_IDX_SHIFT) & 0b11) as u32) << dl_mode::KEY_IDX_SHIFT;
    m |= dl_mode::NEED_RSP;
    if wa {
        m |= dl_mode::WORKING_PDA_CR4;
    }
    m
}

/// A validated RAM code file (`mt76_connac_mcu_send_ram_firmware()`).
#[derive(Debug, Clone, Copy)]
pub struct Ram<'a> {
    file: &'a [u8],
    /// The trailer.
    pub trailer: RamTrailer<'a>,
    table: usize,
    connac2: bool,
    wa: bool,
}

impl<'a> Ram<'a> {
    /// Parse `file`; `wa` for the WA processor's image (MT7915 family).
    /// Every region and its bytes are checked against the file: the
    /// region table must fit before the trailer and the regions' bytes
    /// (laid end to end from offset 0) before the table.
    pub fn parse(file: &'a [u8], connac2: bool, wa: bool) -> Result<Self, FwError> {
        let trailer = RamTrailer::decode(file)?;
        let n = trailer.n_region as usize;
        let table = (file.len() - RAM_TRAILER_LEN)
            .checked_sub(n * RAM_REGION_LEN)
            .ok_or(FwError::RegionBounds { index: 0 })?;
        let r = Self {
            file,
            trailer,
            table,
            connac2,
            wa,
        };
        let mut offset = 0usize;
        for i in 0..n {
            let reg = r.region(i);
            let end = offset
                .checked_add(reg.len as usize)
                .ok_or(FwError::RegionBounds { index: i as u32 })?;
            if end > table {
                return Err(FwError::RegionBounds { index: i as u32 });
            }
            offset = end;
        }
        Ok(r)
    }

    /// Region `i` (`i < n_region`).
    #[must_use]
    pub fn region(&self, i: usize) -> RamRegion {
        let at = self.table + i * RAM_REGION_LEN;
        let raw: &[u8; RAM_REGION_LEN] = self.file[at..at + RAM_REGION_LEN]
            .try_into()
            .expect("checked by parse");
        RamRegion::decode(raw)
    }

    /// The downloads, in order: regions with `FW_FEATURE_NON_DL` are
    /// skipped (their bytes still advance the offset).
    pub fn downloads(&self) -> impl Iterator<Item = Download> + '_ {
        let mut offset = 0usize;
        (0..self.trailer.n_region as usize).filter_map(move |i| {
            let r = self.region(i);
            let start = offset;
            offset += r.len as usize;
            if r.feature_set & feature::NON_DL != 0 {
                return None;
            }
            Some(Download {
                index: i as u32,
                addr: r.addr,
                len: r.len,
                mode: ram_dl_mode(self.connac2, r.feature_set, self.wa),
                data: start..offset,
                unknown_encryption: None,
            })
        })
    }

    /// `FW_START_REQ`'s `(option, addr)`: the address of the last
    /// downloaded region with `FW_FEATURE_OVERRIDE_ADDR` (or 0) and
    /// `FW_START_OVERRIDE` when there is one, `WORKING_PDA_CR4` for WA.
    #[must_use]
    pub fn start(&self) -> (u32, u32) {
        let mut over = 0;
        for i in 0..self.trailer.n_region as usize {
            let r = self.region(i);
            if r.feature_set & feature::NON_DL == 0 && r.feature_set & feature::OVERRIDE_ADDR != 0 {
                over = r.addr;
            }
        }
        let mut option = 0;
        if over != 0 {
            option |= start::OVERRIDE;
        }
        if self.wa {
            option |= start::WORKING_PDA_CR4;
        }
        (option, over)
    }

    /// `mt76_connac_mcu_send_phy_ram_firmware()`'s `FW_START_REQ`: as
    /// [`start`](Self::start) but for the DSP (`FW_START_WORKING_PDA_DSP`
    /// instead of `_CR4`; the regions were downloaded with the WA mode).
    #[must_use]
    pub fn start_dsp(&self) -> (u32, u32) {
        let (option, addr) = self.start();
        (
            (option & !start::WORKING_PDA_CR4) | start::WORKING_PDA_DSP,
            addr,
        )
    }

    /// The file.
    #[must_use]
    pub const fn file(&self) -> &'a [u8] {
        self.file
    }
}

/// `__mt76_mcu_send_firmware()`: the `k`-th chunk of a `len`-byte
/// download in pieces of at most `max` bytes, as `(offset, len)`; `None`
/// past the end. `max` must be non-zero.
#[must_use]
pub const fn chunk(len: usize, max: usize, k: usize) -> Option<(usize, usize)> {
    let Some(off) = k.checked_mul(max) else {
        return None;
    };
    if off >= len {
        return None;
    }
    let rest = len - off;
    Some((off, if rest < max { rest } else { max }))
}

/// How many chunks a `len`-byte download takes.
#[must_use]
pub const fn chunks(len: usize, max: usize) -> usize {
    len.div_ceil(max)
}

/// Build a patch file (tests and models).
pub mod build {
    use super::{PATCH_HDR_LEN, PATCH_SEC_LEN, PATCH_SEC_TYPE_INFO, PatchSection};
    use super::{RAM_REGION_LEN, RAM_TRAILER_LEN, RamRegion};

    /// The size of a patch file with `sections` whose bytes total `data`.
    #[must_use]
    pub const fn patch_len(sections: usize, data: usize) -> usize {
        PATCH_HDR_LEN + sections * PATCH_SEC_LEN + data
    }

    /// Write a patch with `sections` (`(addr, bytes, sec_key_idx)`) into
    /// `out`, which must be [`patch_len`] long. Returns the length.
    pub fn patch(
        out: &mut [u8],
        date: &[u8; 16],
        hw_sw_ver: u32,
        sections: &[(u32, &[u8], u32)],
    ) -> usize {
        let n = sections.len();
        out[..PATCH_HDR_LEN].fill(0);
        out[0..16].copy_from_slice(date);
        out[16..20].copy_from_slice(b"ALPS");
        out[20..24].copy_from_slice(&hw_sw_ver.to_be_bytes());
        out[44..48].copy_from_slice(&(n as u32).to_be_bytes());
        let mut data = PATCH_HDR_LEN + n * PATCH_SEC_LEN;
        for (i, (addr, bytes, key)) in sections.iter().enumerate() {
            let s = PatchSection {
                ty: 0x3000_0000 | PATCH_SEC_TYPE_INFO,
                offs: data as u32,
                size: bytes.len() as u32,
                addr: *addr,
                len: bytes.len() as u32,
                sec_key_idx: *key,
                align_len: 0,
            };
            let at = PATCH_HDR_LEN + i * PATCH_SEC_LEN;
            out[at..at + PATCH_SEC_LEN].copy_from_slice(&s.encode());
            out[data..data + bytes.len()].copy_from_slice(bytes);
            data += bytes.len();
        }
        data
    }

    /// The size of a RAM file with `regions` whose bytes total `data`.
    #[must_use]
    pub const fn ram_len(regions: usize, data: usize) -> usize {
        data + regions * RAM_REGION_LEN + RAM_TRAILER_LEN
    }

    /// Write a RAM file with `regions` (`(addr, bytes, feature_set)`) into
    /// `out`, which must be [`ram_len`] long. Returns the length.
    pub fn ram(
        out: &mut [u8],
        fw_ver: &[u8; 10],
        date: &[u8; 15],
        regions: &[(u32, &[u8], u8)],
    ) -> usize {
        let mut off = 0;
        for (_, bytes, _) in regions {
            out[off..off + bytes.len()].copy_from_slice(bytes);
            off += bytes.len();
        }
        for (addr, bytes, fs) in regions {
            let r = RamRegion {
                decomp_crc: 0,
                decomp_len: 0,
                decomp_blk_sz: 0,
                addr: *addr,
                len: bytes.len() as u32,
                feature_set: *fs,
                ty: 0,
            };
            out[off..off + RAM_REGION_LEN].copy_from_slice(&r.encode());
            off += RAM_REGION_LEN;
        }
        let t = &mut out[off..off + RAM_TRAILER_LEN];
        t.fill(0);
        t[0] = 0x61;
        t[2] = regions.len() as u8;
        t[3] = 1;
        t[7..17].copy_from_slice(fw_ver);
        t[17..32].copy_from_slice(date);
        off + RAM_TRAILER_LEN
    }
}

#[cfg(test)]
#[allow(clippy::many_single_char_names)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn patch_parses_and_plans() {
        let a = [1u8; 100];
        let b = [2u8; 5000];
        let mut f = vec![0u8; build::patch_len(2, 5100)];
        build::patch(
            &mut f,
            b"20211014125036a\0",
            0x8a10_8a10,
            &[(MCU_PATCH_ADDRESS, &a, 0), (0x90_0000, &b, 0x0100_0002)],
        );
        let p = Patch::parse(&f, true).unwrap();
        assert_eq!(p.header.n_region, 2);
        assert_eq!(p.header.hw_sw_ver, 0x8a10_8a10);
        assert_eq!(std::format!("{}", p.header.build_date), "20211014125036a");
        let d: Vec<_> = p.downloads().collect();
        assert_eq!(d.len(), 2);
        assert_eq!(
            (d[0].addr, d[0].len, d[0].mode),
            (MCU_PATCH_ADDRESS, 100, dl_mode::NEED_RSP)
        );
        assert_eq!(&f[d[1].data.clone()], &b[..]);
        // AES, key 2.
        assert_eq!(
            d[1].mode,
            dl_mode::NEED_RSP | dl_mode::ENCRYPT | (2 << 1) | dl_mode::RESET_SEC_IV
        );
        // Not connac2: always plain.
        let p = Patch::parse(&f, false).unwrap();
        assert_eq!(p.section(1).unwrap().mode, dl_mode::NEED_RSP);
    }

    #[test]
    fn patch_errors() {
        assert_eq!(
            Patch::parse(&[0; 10], true).unwrap_err(),
            FwError::Truncated
        );
        let mut f = vec![0u8; build::patch_len(1, 8)];
        build::patch(&mut f, &[0; 16], 0, &[(0, &[0; 8], 0)]);
        let ok = f.clone();
        f[PATCH_HDR_LEN + 3] = 1; // type 0x..01
        assert!(matches!(
            Patch::parse(&f, true),
            Err(FwError::SectionType { index: 0, .. })
        ));
        let mut f = ok.clone();
        f.truncate(f.len() - 1);
        assert_eq!(
            Patch::parse(&f, true).unwrap_err(),
            FwError::SectionBounds { index: 0 }
        );
        let mut f = ok;
        f[44..48].copy_from_slice(&2u32.to_be_bytes());
        assert_eq!(
            Patch::parse(&f, true).unwrap_err(),
            FwError::SectionBounds { index: 1 }
        );
    }

    #[test]
    fn data_modes() {
        assert_eq!(
            patch_data_mode(true, PATCH_SEC_NOT_SUPPORT).mode,
            dl_mode::NEED_RSP
        );
        let s = patch_data_mode(true, 0x0200_0000);
        assert_eq!(
            s.mode,
            dl_mode::NEED_RSP | dl_mode::ENCRYPT | dl_mode::ENCRY_MODE_SEL | dl_mode::RESET_SEC_IV
        );
        assert_eq!(patch_data_mode(true, 0x0700_0000).unknown, Some(7));
        assert_eq!(ram_dl_mode(true, 0, false), dl_mode::NEED_RSP);
        assert_eq!(
            ram_dl_mode(
                true,
                feature::SET_ENCRYPT | (3 << 1) | feature::ENCRY_MODE,
                true
            ),
            dl_mode::NEED_RSP
                | dl_mode::ENCRYPT
                | dl_mode::RESET_SEC_IV
                | dl_mode::KEY_IDX
                | dl_mode::ENCRY_MODE_SEL
                | dl_mode::WORKING_PDA_CR4
        );
        assert_eq!(
            ram_dl_mode(false, feature::ENCRY_MODE, false),
            dl_mode::NEED_RSP
        );
    }

    #[test]
    fn ram_parses_and_plans() {
        let a = [7u8; 300];
        let b = [8u8; 64];
        let c = [9u8; 10];
        let mut f = vec![0u8; build::ram_len(3, 374)];
        build::ram(
            &mut f,
            b"____010000",
            b"20211014125111\0",
            &[
                (0x10_0000, &a, 0),
                (0x20_0000, &b, feature::NON_DL),
                (0x30_0000, &c, feature::OVERRIDE_ADDR),
            ],
        );
        let r = Ram::parse(&f, true, false).unwrap();
        assert_eq!(std::format!("{}", r.trailer.fw_ver), "____010000");
        let d: Vec<_> = r.downloads().collect();
        assert_eq!(d.len(), 2);
        assert_eq!((d[0].addr, d[0].data.clone()), (0x10_0000, 0..300));
        assert_eq!((d[1].addr, d[1].data.clone()), (0x30_0000, 364..374));
        assert_eq!(r.start(), (start::OVERRIDE, 0x30_0000));
        let r = Ram::parse(&f, true, true).unwrap();
        assert_eq!(
            r.start(),
            (start::OVERRIDE | start::WORKING_PDA_CR4, 0x30_0000)
        );
        // A region longer than the data area.
        f[300 + 64 + 10 + 20] = 0xff;
        assert!(matches!(
            Ram::parse(&f, true, false),
            Err(FwError::RegionBounds { .. })
        ));
        assert_eq!(
            Ram::parse(&[0; 35], true, false).unwrap_err(),
            FwError::Truncated
        );
    }

    #[test]
    fn chunking() {
        assert_eq!(chunk(10_000, 4096, 0), Some((0, 4096)));
        assert_eq!(chunk(10_000, 4096, 2), Some((8192, 1808)));
        assert_eq!(chunk(10_000, 4096, 3), None);
        assert_eq!(chunks(10_000, 4096), 3);
        assert_eq!(chunks(0, 4096), 0);
    }

    proptest! {
        #[test]
        fn chunks_tile_the_download(len in 0usize..100_000, max in 1usize..9000) {
            let mut next = 0;
            let mut k = 0;
            while let Some((off, n)) = chunk(len, max, k) {
                prop_assert_eq!(off, next);
                prop_assert!(n >= 1 && n <= max);
                next += n;
                k += 1;
            }
            prop_assert_eq!(next, len);
            prop_assert_eq!(k, chunks(len, max));
        }

        #[test]
        fn decoders_never_panic(f in proptest::collection::vec(any::<u8>(), 0..400), c: bool, w: bool) {
            if let Ok(p) = Patch::parse(&f, c) {
                for d in p.downloads() {
                    prop_assert!(d.data.end <= f.len());
                }
            }
            if let Ok(r) = Ram::parse(&f, c, w) {
                for d in r.downloads() {
                    prop_assert!(d.data.end <= f.len() - RAM_TRAILER_LEN);
                }
                let _ = r.start();
            }
        }

        #[test]
        fn ram_round_trips(regs in proptest::collection::vec((any::<u32>(), 0usize..200, any::<u8>()), 0..6)) {
            let bodies: Vec<Vec<u8>> = regs.iter().enumerate().map(|(i, r)| vec![i as u8; r.1]).collect();
            let spec: Vec<(u32, &[u8], u8)> = regs.iter().zip(&bodies).map(|(r, b)| (r.0, &b[..], r.2)).collect();
            let total: usize = bodies.iter().map(Vec::len).sum();
            let mut f = vec![0u8; build::ram_len(spec.len(), total)];
            build::ram(&mut f, &[b'v'; 10], &[b'd'; 15], &spec);
            let r = Ram::parse(&f, true, false).unwrap();
            let dl: Vec<_> = r.downloads().collect();
            let want: Vec<_> = spec.iter().filter(|s| s.2 & feature::NON_DL == 0).collect();
            prop_assert_eq!(dl.len(), want.len());
            for (d, s) in dl.iter().zip(want) {
                prop_assert_eq!(d.addr, s.0);
                prop_assert_eq!(&f[d.data.clone()], s.1);
                prop_assert_eq!(d.mode & dl_mode::NEED_RSP, dl_mode::NEED_RSP);
            }
        }

        #[test]
        fn patch_round_trips(secs in proptest::collection::vec((any::<u32>(), 0usize..300, any::<u32>()), 0..5)) {
            let bodies: Vec<Vec<u8>> = secs.iter().enumerate().map(|(i, s)| vec![i as u8 ^ 0x5a; s.1]).collect();
            let spec: Vec<(u32, &[u8], u32)> = secs.iter().zip(&bodies).map(|(s, b)| (s.0, &b[..], s.2)).collect();
            let total: usize = bodies.iter().map(Vec::len).sum();
            let mut f = vec![0u8; build::patch_len(spec.len(), total)];
            build::patch(&mut f, &[b'2'; 16], 1, &spec);
            let p = Patch::parse(&f, true).unwrap();
            let dl: Vec<_> = p.downloads().collect();
            prop_assert_eq!(dl.len(), spec.len());
            for (d, s) in dl.iter().zip(&spec) {
                prop_assert_eq!(d.addr, s.0);
                prop_assert_eq!(&f[d.data.clone()], s.1);
                prop_assert_eq!(d.mode, patch_data_mode(true, s.2).mode);
            }
        }
    }
}
