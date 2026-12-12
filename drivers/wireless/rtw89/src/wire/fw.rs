//! The firmware file (Linux `fw.c`, `fw.h`): the multi-firmware container
//! (`struct rtw89_mfw_hdr`, `rtw89_mfw_recognize()`), the firmware header
//! in its two versions (`struct rtw89_fw_hdr`/`_v1`,
//! `rtw89_fw_hdr_parser_v0()`/`_v1()`), its sections and their security
//! trailers (`__parse_security_section()`, `__parse_formatted_mssc()`), and
//! the header as downloaded (`__rtw89_fw_download_tweak_hdr_v0()`/`_v1()`).
//!
//! The file is the caller's bytes (`request_firmware()` is the caller's);
//! nothing here allocates: a parsed [`FwBin`] is a fixed array of at most
//! [`SECTION_MAX`] [`Section`]s with offsets into the suit.
//!
//! Secure boot is not modelled: Linux reads it from e-fuse
//! (`efuse_read_fw_secure`), and with it off a security section's
//! signatures are skipped, not selected. That is what [`FwBin`] does; the
//! key selection of a secure-boot part is a known gap.

use core::fmt;

/// `RTW89_MFW_SIG`: the first byte of a multi-firmware container.
pub const MFW_SIG: u8 = 0xff;
/// Bytes of `struct rtw89_mfw_hdr` before its entries.
pub const MFW_HDR_SIZE: usize = 16;
/// Bytes of one `struct rtw89_mfw_info`.
pub const MFW_INFO_SIZE: usize = 16;
/// `FWDL_SECTION_MAX_NUM`.
pub const SECTION_MAX: usize = 10;
/// `FWDL_SECTION_CHKSUM_LEN`: bytes a section's checksum adds.
pub const SECTION_CHKSUM_LEN: u32 = 8;
/// `FWDL_SECTION_PER_PKT_LEN`: the AX download part size.
pub const SECTION_PER_PKT_LEN: u32 = 2020;
/// `FWDL_SECURITY_SECTION_TYPE`.
pub const SECURITY_SECTION_TYPE: u8 = 9;
/// `FWDL_SECURITY_SIGLEN`.
pub const SECURITY_SIGLEN: u32 = 512;
/// `FWDL_SECURITY_CHKSUM_LEN`.
pub const SECURITY_CHKSUM_LEN: u32 = 8;
/// `FWDL_MSS_POOL_DEFKEYSETS_SIZE`.
pub const MSS_POOL_DEFKEYSETS_SIZE: u32 = 8;
/// `FORMATTED_MSSC`: the MSSC value that announces an MSS key pool.
pub const FORMATTED_MSSC: u32 = 0xff;
/// `mss_signature[]`: "MSSKPOOL".
pub const MSS_SIGNATURE: [u8; 8] = *b"MSSKPOOL";
/// Bytes of `struct rtw89_fw_mss_pool_hdr`.
pub const MSS_POOL_HDR_SIZE: u32 = 32;
/// Bytes of the v0 header before its sections.
pub const HDR_V0_SIZE: usize = 32;
/// Bytes of the v1 header before its sections.
pub const HDR_V1_SIZE: usize = 48;
/// Bytes of one section header (either version).
pub const SECTION_HDR_SIZE: usize = 16;
/// The largest header [`FwBin::download_header`] produces.
pub const HDR_MAX: usize = HDR_V1_SIZE + SECTION_MAX * SECTION_HDR_SIZE;

/// Why a firmware file was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwError {
    /// Shorter than a header it announces ("fw header truncated").
    Truncated,
    /// A section count of 0 or above [`SECTION_MAX`] ("invalid fw section num").
    SectionCount(u32),
    /// A header version other than 0 or 1 ("Unknown firmware header version").
    HeaderVersion(u8),
    /// The dynamic header's length disagrees ("invalid fw dynamic header len").
    DynamicHeader,
    /// The sections do not end where the file does ("fw bin size").
    BinSize,
    /// A formatted MSSC pool without its signature ("wrong MSS signature").
    MssSignature,
    /// An MSS remap table format other than the bitmask.
    MssFormat(u8),
    /// The MSS pool's key offset disagrees with its table ("MSS Key Pool Format Error").
    MssLayout,
    /// A container with no entries ("mfw header has no fw entry").
    NoEntries,
    /// A container entry beyond the file ("out of address").
    OutOfRange,
    /// No entry of the wanted type for this cut ("no suitable firmware found").
    NoSuitable,
    /// A legacy (single) file asked for a type other than normal.
    Legacy,
}

impl fmt::Display for FwError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated => f.write_str("header truncated"),
            Self::SectionCount(n) => write!(f, "invalid section count {n}"),
            Self::HeaderVersion(v) => write!(f, "unknown header version {v}"),
            Self::DynamicHeader => f.write_str("invalid dynamic header length"),
            Self::BinSize => f.write_str("sections do not end at the file's end"),
            Self::MssSignature => f.write_str("wrong MSS signature"),
            Self::MssFormat(v) => write!(f, "MSS remap table format {v:#x}"),
            Self::MssLayout => f.write_str("MSS key pool layout"),
            Self::NoEntries => f.write_str("container has no entries"),
            Self::OutOfRange => f.write_str("container entry beyond the file"),
            Self::NoSuitable => f.write_str("no suitable firmware in the container"),
            Self::Legacy => f.write_str("legacy file holds only normal firmware"),
        }
    }
}

impl core::error::Error for FwError {}

/// `enum rtw89_fw_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FwType {
    /// `RTW89_FW_NORMAL`.
    Normal = 1,
    /// `RTW89_FW_WOWLAN`.
    Wowlan = 3,
    /// `RTW89_FW_NORMAL_CE`.
    NormalCe = 5,
    /// `RTW89_FW_NORMAL_B`.
    NormalB = 14,
    /// `RTW89_FW_WOWLAN_B`.
    WowlanB = 15,
    /// `RTW89_FW_BBMCU0`.
    Bbmcu0 = 64,
    /// `RTW89_FW_BBMCU1`.
    Bbmcu1 = 65,
    /// `RTW89_FW_LOGFMT`.
    LogFmt = 255,
}

#[inline]
fn le32(b: &[u8], at: usize) -> Option<u32> {
    let s = b.get(at..at.checked_add(4)?)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

#[inline]
fn le16(b: &[u8], at: usize) -> Option<u16> {
    let s = b.get(at..at.checked_add(2)?)?;
    Some(u16::from_le_bytes([s[0], s[1]]))
}

#[inline]
const fn bits(w: u32, hi: u32, lo: u32) -> u32 {
    (w >> lo) & ((1u32 << (hi - lo)) << 1).wrapping_sub(1)
}

/// One `struct rtw89_mfw_info` entry of a container.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MfwEntry {
    /// The chip cut this firmware is for.
    pub cv: u8,
    /// `enum rtw89_fw_type` as stored.
    pub ty: u8,
    /// A manufacturing-test firmware (never chosen).
    pub mp: bool,
    /// Offset of the suit in the file.
    pub shift: u32,
    /// Bytes of the suit.
    pub size: u32,
}

/// The entries of a container, `None` for a legacy single firmware
/// (`rtw89_mfw_get_hdr_ptr()`), an error if the entry table runs past the
/// file (`rtw89_mfw_validate_hdr()`).
pub fn mfw_entries(file: &[u8]) -> Result<Option<impl Iterator<Item = MfwEntry> + '_>, FwError> {
    if file.len() < MFW_HDR_SIZE || file[0] != MFW_SIG {
        return Ok(None);
    }
    let n = usize::from(file[1]);
    if n == 0 {
        return Err(FwError::NoEntries);
    }
    if MFW_HDR_SIZE + n * MFW_INFO_SIZE > file.len() {
        return Err(FwError::OutOfRange);
    }
    Ok(Some((0..n).map(move |i| {
        let at = MFW_HDR_SIZE + i * MFW_INFO_SIZE;
        MfwEntry {
            cv: file[at],
            ty: file[at + 1],
            mp: file[at + 2] != 0,
            shift: le32(file, at + 4).unwrap_or(0),
            size: le32(file, at + 8).unwrap_or(0),
        }
    })))
}

/// `rtw89_mfw_recognize()`: the suit of type `ty` for a chip of cut `cv`
/// within `file`: the entry of that type with the largest cut not above
/// `cv` that is not a manufacturing-test build (the first of type
/// `LogFmt`). A legacy file is the normal firmware itself.
pub fn select(file: &[u8], ty: FwType, cv: u8) -> Result<&[u8], FwError> {
    let Some(entries) = mfw_entries(file)? else {
        return if ty == FwType::Normal {
            Ok(file)
        } else {
            Err(FwError::Legacy)
        };
    };
    let mut best: Option<MfwEntry> = None;
    for e in entries {
        if e.ty != ty as u8 {
            continue;
        }
        if ty == FwType::LogFmt {
            best = Some(e);
            break;
        }
        if e.cv <= cv && !e.mp && best.is_none_or(|b| b.cv < e.cv) {
            best = Some(e);
        }
    }
    let e = best.ok_or(FwError::NoSuitable)?;
    let start = e.shift as usize;
    let end = start
        .checked_add(e.size as usize)
        .ok_or(FwError::OutOfRange)?;
    file.get(start..end).ok_or(FwError::OutOfRange)
}

/// The firmware's identity (`rtw89_fw_update_ver_v0()`/`_v1()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwVersion {
    /// Header version (0 or 1).
    pub hdr_ver: u8,
    /// Major.
    pub major: u8,
    /// Minor.
    pub minor: u8,
    /// Sub-version.
    pub sub: u8,
    /// Sub-index.
    pub idx: u8,
    /// Commit id.
    pub commit: u32,
    /// H2C command version.
    pub cmd_ver: u8,
    /// Build year.
    pub year: u16,
    /// Build month.
    pub month: u8,
    /// Build day.
    pub date: u8,
}

impl fmt::Display for FwVersion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{}.{}.{}.{} ({:08x}), cmd version {}",
            self.major, self.minor, self.sub, self.idx, self.commit, self.cmd_ver
        )
    }
}

/// One section of the firmware (`struct rtw89_fw_hdr_section_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Section {
    /// `SECTIONTYPE`.
    pub ty: u8,
    /// Bytes downloaded (`SEC_SIZE`, plus [`SECTION_CHKSUM_LEN`] with `CHECKSUM`).
    pub len: u32,
    /// `REDL`.
    pub redl: bool,
    /// `DL_ADDR` (masked to 29 bits in v0, as Linux).
    pub dladdr: u32,
    /// Offset of the section's bytes in the suit.
    pub offset: u32,
    /// `MSSC`: signatures after a security section.
    pub mssc: u32,
    /// Bytes of signatures/key pool after the section (not downloaded).
    pub mssc_len: u32,
    /// Not downloaded (a second formatted security section,
    /// `section_info->ignore`).
    pub ignore: bool,
}

/// A parsed firmware suit (`struct rtw89_fw_bin_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwBin {
    /// Version fields.
    pub version: FwVersion,
    /// `DYN_HDR`.
    pub dynamic_hdr: bool,
    /// `IDMEM_SHARE_MODE`.
    pub idmem_share_mode: u8,
    /// v1 `DSP_CHKSUM`.
    pub dsp_checksum: bool,
    /// Bytes of each download packet.
    pub part_size: u32,
    /// Bytes of the header including any dynamic header.
    pub hdr_len: u32,
    /// Bytes of the dynamic header (not downloaded).
    pub dynamic_hdr_len: u32,
    /// Whether a security section exists.
    pub secure_section: bool,
    sections: [Section; SECTION_MAX],
    count: u8,
}

/// Which firmware generation a parser is reading for: AX downloads in
/// fixed [`SECTION_PER_PKT_LEN`] parts, BE in the header's `PART_SIZE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartSize {
    /// AX: `FWDL_SECTION_PER_PKT_LEN`.
    Fixed,
    /// BE: the header's `PART_SIZE`.
    FromHeader,
}

impl FwBin {
    /// `rtw89_fw_hdr_parser()`: parse a suit's header and walk its
    /// sections. The section bytes must end exactly at the suit's end.
    pub fn parse(suit: &[u8], part: PartSize) -> Result<Self, FwError> {
        let w3 = le32(suit, 12).ok_or(FwError::Truncated)?;
        match bits(w3, 31, 24) {
            0 => Self::parse_v0(suit, part),
            1 => Self::parse_v1(suit, part),
            v => Err(FwError::HeaderVersion(v as u8)),
        }
    }

    fn parse_v0(fw: &[u8], part: PartSize) -> Result<Self, FwError> {
        let w = |i: usize| le32(fw, 4 * i).ok_or(FwError::Truncated);
        if fw.len() < HDR_V0_SIZE {
            return Err(FwError::Truncated);
        }
        let (w1, w2, w3, w4, w5, w6, w7) = (w(1)?, w(2)?, w(3)?, w(4)?, w(5)?, w(6)?, w(7)?);
        let version = FwVersion {
            hdr_ver: 0,
            major: bits(w1, 7, 0) as u8,
            minor: bits(w1, 15, 8) as u8,
            sub: bits(w1, 23, 16) as u8,
            idx: bits(w1, 31, 24) as u8,
            commit: w2,
            cmd_ver: bits(w7, 31, 24) as u8,
            year: w5 as u16,
            month: bits(w4, 7, 0) as u8,
            date: bits(w4, 15, 8) as u8,
        };
        let n = bits(w6, 15, 8);
        let dyn_hdr = w7 & (1 << 16) != 0;
        let mut bin = Self::empty(version, dyn_hdr, bits(w7, 21, 18) as u8, false);
        bin.part_size = match part {
            PartSize::Fixed => SECTION_PER_PKT_LEN,
            PartSize::FromHeader => bits(w7, 15, 0),
        };
        let hdr_dyn_len = bits(w3, 23, 16);
        bin.walk(fw, HDR_V0_SIZE, n, hdr_dyn_len, 0)?;
        Ok(bin)
    }

    fn parse_v1(fw: &[u8], part: PartSize) -> Result<Self, FwError> {
        let w = |i: usize| le32(fw, 4 * i).ok_or(FwError::Truncated);
        if fw.len() < HDR_V1_SIZE {
            return Err(FwError::Truncated);
        }
        let (w1, w2, w4, w5, w6, w7) = (w(1)?, w(2)?, w(4)?, w(5)?, w(6)?, w(7)?);
        let version = FwVersion {
            hdr_ver: 1,
            major: bits(w1, 7, 0) as u8,
            minor: bits(w1, 15, 8) as u8,
            sub: bits(w1, 23, 16) as u8,
            idx: bits(w1, 31, 24) as u8,
            commit: w2,
            // linux: rtw89_fw_update_ver_v1() reads FW_HDR_V1_W3_CMD_VERSERION from w7
            cmd_ver: bits(w7, 23, 16) as u8,
            year: bits(w5, 15, 0) as u16,
            month: bits(w4, 7, 0) as u8,
            date: bits(w4, 15, 8) as u8,
        };
        let n = bits(w6, 15, 8);
        let dyn_hdr = w7 & (1 << 16) != 0;
        let mut bin = Self::empty(
            version,
            dyn_hdr,
            bits(w7, 21, 18) as u8,
            w6 & (1 << 24) != 0,
        );
        bin.part_size = match part {
            PartSize::Fixed => SECTION_PER_PKT_LEN,
            PartSize::FromHeader => bits(w7, 15, 0),
        };
        let hdr_dyn_len = bits(w5, 31, 16);
        bin.walk(fw, HDR_V1_SIZE, n, hdr_dyn_len, 1)?;
        Ok(bin)
    }

    const fn empty(version: FwVersion, dynamic_hdr: bool, idmem: u8, dsp: bool) -> Self {
        Self {
            version,
            dynamic_hdr,
            idmem_share_mode: idmem,
            dsp_checksum: dsp,
            part_size: SECTION_PER_PKT_LEN,
            hdr_len: 0,
            dynamic_hdr_len: 0,
            secure_section: false,
            sections: [Section {
                ty: 0,
                len: 0,
                redl: false,
                dladdr: 0,
                offset: 0,
                mssc: 0,
                mssc_len: 0,
                ignore: false,
            }; SECTION_MAX],
            count: 0,
        }
    }

    /// The shared walk of both parsers: count, header length, dynamic
    /// header, each section and its security trailer, the end.
    fn walk(
        &mut self,
        fw: &[u8],
        base: usize,
        n: u32,
        dyn_len: u32,
        ver: u8,
    ) -> Result<(), FwError> {
        if n == 0 || n as usize > SECTION_MAX {
            return Err(FwError::SectionCount(n));
        }
        let base_hdr_len = (base + n as usize * SECTION_HDR_SIZE) as u32;
        if base_hdr_len as usize > fw.len() {
            return Err(FwError::Truncated);
        }
        if self.dynamic_hdr {
            self.hdr_len = dyn_len;
            self.dynamic_hdr_len = dyn_len
                .checked_sub(base_hdr_len)
                .ok_or(FwError::DynamicHeader)?;
            let got = le32(fw, base_hdr_len as usize).ok_or(FwError::Truncated)?;
            if got != self.dynamic_hdr_len {
                return Err(FwError::DynamicHeader);
            }
        } else {
            self.hdr_len = base_hdr_len;
            self.dynamic_hdr_len = 0;
        }
        let mut bin = u64::from(self.hdr_len);
        for i in 0..n as usize {
            let at = base + i * SECTION_HDR_SIZE;
            let w0 = le32(fw, at).ok_or(FwError::Truncated)?;
            let w1 = le32(fw, at + 4).ok_or(FwError::Truncated)?;
            let w2 = le32(fw, at + 8).ok_or(FwError::Truncated)?;
            let mut s = Section {
                ty: bits(w1, 27, 24) as u8,
                len: bits(w1, 23, 0),
                redl: w1 & (1 << 29) != 0,
                dladdr: if ver == 0 { w0 & 0x1fff_ffff } else { w0 },
                offset: u32::try_from(bin).map_err(|_| FwError::BinSize)?,
                ..Section::default()
            };
            if w1 & (1 << 28) != 0 {
                s.len += SECTION_CHKSUM_LEN;
            }
            if s.ty == SECURITY_SECTION_TYPE {
                s.mssc = if ver == 0 { w2 } else { w2 & 0xff };
                self.security(fw, &mut s)?;
            }
            bin += u64::from(s.len) + u64::from(s.mssc_len);
            self.sections[i] = s;
        }
        self.count = n as u8;
        if bin != fw.len() as u64 {
            return Err(FwError::BinSize);
        }
        Ok(())
    }

    /// `__parse_security_section()` with secure boot off.
    fn security(&mut self, fw: &[u8], s: &mut Section) -> Result<(), FwError> {
        if s.mssc & 0xff == FORMATTED_MSSC {
            // linux: __parse_formatted_mssc()
            let pool = (s.offset as usize)
                .checked_add(s.len as usize)
                .filter(|p| {
                    p.checked_add(MSS_POOL_HDR_SIZE as usize)
                        .is_some_and(|e| e <= fw.len())
                })
                .ok_or(FwError::Truncated)?;
            let sig = &fw[pool..pool + 8];
            if sig != MSS_SIGNATURE {
                return Err(FwError::MssSignature);
            }
            let key_raw_offset = le32(fw, pool + 12).ok_or(FwError::Truncated)?;
            let defen = fw[pool + 16];
            let rmpfmt = fw[pool + 20];
            let mssdev_max = fw[pool + 21];
            let keypair_num = le16(fw, pool + 22).ok_or(FwError::Truncated)?;
            let msscust_max = le16(fw, pool + 24).ok_or(FwError::Truncated)?;
            let msskey_num_max = le16(fw, pool + 26).ok_or(FwError::Truncated)?;
            if rmpfmt != 0 {
                return Err(FwError::MssFormat(rmpfmt));
            }
            let rmp64 =
                (u64::from(msskey_num_max) * u64::from(msscust_max) * u64::from(mssdev_max)) >> 3;
            let mut rmp = u32::try_from(rmp64).map_err(|_| FwError::MssLayout)?;
            if defen != 0 {
                rmp += MSS_POOL_DEFKEYSETS_SIZE;
            }
            if rmp.checked_add(MSS_POOL_HDR_SIZE) != Some(key_raw_offset) {
                return Err(FwError::MssLayout);
            }
            let mut key_sign_len =
                u32::from(le16(fw, s.offset as usize + 60).ok_or(FwError::Truncated)?) >> 2;
            if key_sign_len == 0 {
                key_sign_len = 512;
            }
            if self.dsp_checksum {
                key_sign_len += SECURITY_CHKSUM_LEN;
            }
            s.mssc_len = u32::try_from(
                u64::from(MSS_POOL_HDR_SIZE)
                    + u64::from(rmp)
                    + u64::from(keypair_num) * u64::from(key_sign_len),
            )
            .map_err(|_| FwError::MssLayout)?;
            if self.secure_section {
                s.ignore = true;
            }
            self.secure_section = true;
        } else {
            s.mssc_len = s.mssc.saturating_mul(SECURITY_SIGLEN);
            if self.dsp_checksum {
                s.mssc_len = s
                    .mssc_len
                    .saturating_add(s.mssc.saturating_mul(SECURITY_CHKSUM_LEN));
            }
            self.secure_section = true;
        }
        Ok(())
    }

    /// The sections, in file order.
    #[inline]
    #[must_use]
    pub fn sections(&self) -> &[Section] {
        &self.sections[..usize::from(self.count)]
    }

    /// Bytes downloaded in total (the sections not ignored).
    #[must_use]
    pub fn download_len(&self) -> u64 {
        self.sections()
            .iter()
            .filter(|s| !s.ignore)
            .map(|s| u64::from(s.len))
            .sum()
    }

    /// The header as `__rtw89_fw_download_hdr()` sends it: the first
    /// `hdr_len - dynamic_hdr_len` bytes of the suit with `PART_SIZE`
    /// rewritten, and (v1) the ignored sections removed and `SEC_NUM`
    /// lowered. Returns the bytes written to `out`.
    #[must_use]
    pub fn download_header(&self, suit: &[u8], out: &mut [u8; HDR_MAX]) -> usize {
        let len = (self.hdr_len - self.dynamic_hdr_len) as usize;
        let base = if self.version.hdr_ver == 0 {
            HDR_V0_SIZE
        } else {
            HDR_V1_SIZE
        };
        let len = len.min(HDR_MAX).min(suit.len());
        out[..len].copy_from_slice(&suit[..len]);
        // linux: le32p_replace_bits(&fw_hdr->w7, info->part_size, FW_HDR_W7_PART_SIZE)
        let mut w7 = u32::from_le_bytes([out[28], out[29], out[30], out[31]]);
        w7 = (w7 & !0xffff) | (self.part_size & 0xffff);
        out[28..32].copy_from_slice(&w7.to_le_bytes());
        if self.version.hdr_ver == 0 {
            return len;
        }
        // linux: __rtw89_fw_download_tweak_hdr_v1(): compact the kept sections.
        let mut dst = 0;
        for (i, s) in self.sections().iter().enumerate() {
            if s.ignore {
                continue;
            }
            if dst != i {
                let from = base + i * SECTION_HDR_SIZE;
                let to = base + dst * SECTION_HDR_SIZE;
                out.copy_within(from..from + SECTION_HDR_SIZE, to);
            }
            dst += 1;
        }
        let mut w6 = u32::from_le_bytes([out[24], out[25], out[26], out[27]]);
        w6 = (w6 & !0xff00) | ((dst as u32) << 8);
        out[24..28].copy_from_slice(&w6.to_le_bytes());
        len - (usize::from(self.count) - dst) * SECTION_HDR_SIZE
    }
}

/// Build a v0 suit from parts (for models, tests and demos): a header
/// with `sections` (type, download address, bytes, checksum flag) and the
/// bytes concatenated. Writes into `out` and returns the length.
#[must_use]
pub fn build_v0(
    version: (u8, u8, u8, u8),
    sections: &[(u8, u32, &[u8], bool)],
    out: &mut [u8],
) -> usize {
    let n = sections.len();
    let hdr = HDR_V0_SIZE + n * SECTION_HDR_SIZE;
    out[..hdr].fill(0);
    let w1 = u32::from(version.0)
        | (u32::from(version.1) << 8)
        | (u32::from(version.2) << 16)
        | (u32::from(version.3) << 24);
    out[4..8].copy_from_slice(&w1.to_le_bytes());
    out[8..12].copy_from_slice(&0x1234_5678u32.to_le_bytes());
    out[20..24].copy_from_slice(&2024u32.to_le_bytes());
    out[24..28].copy_from_slice(&((n as u32) << 8).to_le_bytes());
    let mut at = hdr;
    for (i, (ty, addr, bytes, csum)) in sections.iter().enumerate() {
        let sh = HDR_V0_SIZE + i * SECTION_HDR_SIZE;
        let size = bytes.len() as u32 - if *csum { SECTION_CHKSUM_LEN } else { 0 };
        let w1 =
            (size & 0xff_ffff) | (u32::from(*ty & 0xf) << 24) | if *csum { 1 << 28 } else { 0 };
        out[sh..sh + 4].copy_from_slice(&addr.to_le_bytes());
        out[sh + 4..sh + 8].copy_from_slice(&w1.to_le_bytes());
        out[at..at + bytes.len()].copy_from_slice(bytes);
        at += bytes.len();
    }
    at
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn suit(secs: &[(u8, u32, Vec<u8>, bool)]) -> Vec<u8> {
        let refs: Vec<(u8, u32, &[u8], bool)> = secs
            .iter()
            .map(|(t, a, b, c)| (*t, *a, &b[..], *c))
            .collect();
        let mut out = vec![0u8; 4096 + secs.iter().map(|s| s.2.len()).sum::<usize>()];
        let n = build_v0((0, 27, 36, 1), &refs, &mut out);
        out.truncate(n);
        out
    }

    #[test]
    fn a_built_suit_parses() {
        let s = suit(&[
            (5, 0x2000_0000, vec![1; 100], false),
            (6, 0x0010_0000, vec![2; 4008], true),
        ]);
        let bin = FwBin::parse(&s, PartSize::Fixed).unwrap();
        assert_eq!(
            (bin.version.major, bin.version.minor, bin.version.sub),
            (0, 27, 36)
        );
        assert_eq!(bin.sections().len(), 2);
        assert_eq!(bin.sections()[0].offset, 64);
        assert_eq!(bin.sections()[0].dladdr, 0); // masked to 29 bits
        assert_eq!(bin.sections()[1].len, 4008);
        assert_eq!(bin.part_size, SECTION_PER_PKT_LEN);
        let mut hdr = [0u8; HDR_MAX];
        let n = bin.download_header(&s, &mut hdr);
        assert_eq!(n, 64);
        assert_eq!(
            u32::from_le_bytes(hdr[28..32].try_into().unwrap()) & 0xffff,
            2020
        );
    }

    #[test]
    fn rejections() {
        let mut s = suit(&[(5, 0, vec![1; 16], false)]);
        assert_eq!(
            FwBin::parse(&s[..20], PartSize::Fixed),
            Err(FwError::Truncated)
        );
        s.push(0);
        assert_eq!(FwBin::parse(&s, PartSize::Fixed), Err(FwError::BinSize));
        let mut z = suit(&[(5, 0, vec![1; 16], false)]);
        z[25] = 0;
        assert_eq!(
            FwBin::parse(&z, PartSize::Fixed),
            Err(FwError::SectionCount(0))
        );
        z[15] = 7;
        assert_eq!(
            FwBin::parse(&z, PartSize::Fixed),
            Err(FwError::HeaderVersion(7))
        );
    }

    #[test]
    fn security_sections_skip_their_signatures() {
        // Non-formatted: MSSC 2 signatures of 512 bytes after the section.
        let mut s = suit(&[(9, 0, vec![3; 64], false)]);
        let mssc_at = HDR_V0_SIZE + 8;
        s[mssc_at..mssc_at + 4].copy_from_slice(&2u32.to_le_bytes());
        s.extend(core::iter::repeat_n(0xee, 1024));
        let bin = FwBin::parse(&s, PartSize::Fixed).unwrap();
        assert!(bin.secure_section);
        assert_eq!(bin.sections()[0].mssc_len, 1024);
        assert_eq!(bin.download_len(), 64);
    }

    #[test]
    fn containers_pick_the_closest_cut() {
        let a = suit(&[(5, 0, vec![1; 8], false)]);
        let b = suit(&[(5, 0, vec![2; 8], false)]);
        let mut f = vec![0u8; MFW_HDR_SIZE + 3 * MFW_INFO_SIZE];
        f[0] = MFW_SIG;
        f[1] = 3;
        let mut put = |i: usize, cv: u8, ty: u8, mp: u8, shift: usize, size: usize| {
            let at = MFW_HDR_SIZE + i * MFW_INFO_SIZE;
            f[at] = cv;
            f[at + 1] = ty;
            f[at + 2] = mp;
            f[at + 4..at + 8].copy_from_slice(&(shift as u32).to_le_bytes());
            f[at + 8..at + 12].copy_from_slice(&(size as u32).to_le_bytes());
        };
        let base = MFW_HDR_SIZE + 3 * MFW_INFO_SIZE;
        put(0, 0, 1, 0, base, a.len());
        put(1, 1, 1, 0, base + a.len(), b.len());
        put(2, 1, 1, 1, base, a.len());
        f.extend_from_slice(&a);
        f.extend_from_slice(&b);
        assert_eq!(select(&f, FwType::Normal, 0).unwrap(), &a[..]);
        assert_eq!(select(&f, FwType::Normal, 2).unwrap(), &b[..]);
        assert_eq!(select(&f, FwType::Wowlan, 2), Err(FwError::NoSuitable));
        assert_eq!(select(&a, FwType::Normal, 0).unwrap(), &a[..]);
        assert_eq!(select(&a, FwType::Wowlan, 0), Err(FwError::Legacy));
    }

    proptest! {
        /// The parser never panics, and what it accepts lies within the file.
        #[test]
        fn parse_is_total(bytes in proptest::collection::vec(any::<u8>(), 0..600)) {
            if let Ok(bin) = FwBin::parse(&bytes, PartSize::FromHeader) {
                for s in bin.sections() {
                    prop_assert!(u64::from(s.offset) + u64::from(s.len) <= bytes.len() as u64);
                }
            }
            let _ = select(&bytes, FwType::Normal, 3);
        }

        /// Against the builder: any section list round-trips.
        #[test]
        fn built_suits_round_trip(lens in proptest::collection::vec((1usize..300, any::<bool>()), 1..=SECTION_MAX)) {
            let secs: Vec<(u8, u32, Vec<u8>, bool)> = lens.iter().enumerate()
                .map(|(i, &(l, c))| (5, (i as u32) << 12, vec![i as u8; l + if c { 8 } else { 0 }], c))
                .collect();
            let s = suit(&secs);
            let bin = FwBin::parse(&s, PartSize::Fixed).unwrap();
            prop_assert_eq!(bin.sections().len(), secs.len());
            for (got, want) in bin.sections().iter().zip(&secs) {
                prop_assert_eq!(got.len as usize, want.2.len());
                prop_assert_eq!(&s[got.offset as usize..(got.offset + got.len) as usize], &want.2[..]);
            }
        }
    }
}
