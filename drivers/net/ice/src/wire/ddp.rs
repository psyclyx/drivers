//! The Dynamic Device Personalization package, as a pure codec (Linux
//! `ice_ddp.h`, `ice_ddp.c`: `ice_verify_pkg()`, `ice_find_seg_in_pkg()`,
//! `ice_find_buf_table()`, `ice_pkg_val_buf()`, `ice_pkg_enum_section()`,
//! `ice_init_pkg_info()`, `ice_chk_pkg_version()`, `ice_chk_pkg_compat()`,
//! `ice_get_ddp_pkg_state()`, and the download order of
//! `ice_download_pkg_with_sig_seg()` / `ice_dwnld_cfg_bufs()` /
//! `ice_ddp_send_hunk()`).
//!
//! The package (`ice.pkg`) is the caller's blob: a header naming segments
//! by offset; an ice segment (per MAC family) holding a device table, an
//! NVM table and a table of 4 KiB buffers of typed sections; optional
//! signing segments that each authorise a run of one configuration
//! segment's buffers. [`Package::parse`] checks every offset and length
//! against the blob (Linux's `ice_verify_pkg()` checks the segment
//! headers; the tables inside a segment it trusts, this does not), and
//! [`Package::plan`] yields the buffers in the order firmware must
//! receive them, the last one flagged as Linux's "hunk" sender flags it.

use hw::ByteSource;

/// `ICE_PKG_BUF_SIZE`.
pub const BUF_SIZE: usize = 4096;
/// `sizeof(struct ice_generic_seg_hdr)`.
pub const SEG_HDR_SIZE: usize = 44;
/// Offset of the buffer table in a signing segment (`struct ice_sign_seg`).
pub const SIGN_SEG_BUF_TABLE: usize = SEG_HDR_SIZE + 24 + 40;
/// `ICE_PKG_NAME_SIZE`.
pub const NAME_SIZE: usize = 32;
/// `ICE_META_SECT_NAME_SIZE` / `ICE_SEG_NAME_SIZE`.
pub const SECT_NAME_SIZE: usize = 28;
/// `ICE_METADATA_BUF`: a buffer whose first section has this bit is
/// metadata, never sent to firmware ("their presence means we are done").
pub const METADATA_BUF: u32 = 0x8000_0000;
/// `ICE_SID_METADATA`: the section with the package version and name.
pub const SID_METADATA: u32 = 1;
/// `ICE_MIN_S_COUNT` / `ICE_MAX_S_COUNT`.
pub const SECTIONS: core::ops::RangeInclusive<u16> = 1..=511;
/// `ICE_MIN_S_DATA_END` / `ICE_MAX_S_DATA_END`.
pub const DATA_END: core::ops::RangeInclusive<u16> = 12..=4096;
/// `ICE_MIN_S_OFF` / `ICE_MAX_S_OFF`.
pub const SECT_OFF: core::ops::RangeInclusive<u16> = 12..=4095;
/// `ICE_MIN_S_SZ` / `ICE_MAX_S_SZ`.
pub const SECT_SZ: core::ops::RangeInclusive<u16> = 1..=4084;
/// `ICE_SIGN_SEG_FLAGS_VALID`.
pub const SIGN_FLAGS_VALID: u32 = 0x8000_0000;
/// `ICE_SIGN_SEG_FLAGS_LAST`.
pub const SIGN_FLAGS_LAST: u32 = 0x0000_0001;

/// Segment types (`SEGMENT_TYPE_*`).
pub mod seg_type {
    /// Global metadata.
    pub const METADATA: u32 = 0x0000_0001;
    /// The E810 (and E822/E823/E825) ice segment.
    pub const ICE_E810: u32 = 0x0000_0010;
    /// The E830 ice segment.
    pub const ICE_E830: u32 = 0x0000_0017;
    /// Run-time configuration.
    pub const ICE_RUN_TIME_CFG: u32 = 0x0000_0020;
    /// A signing segment.
    pub const SIGNING: u32 = 0x0000_1001;
}

/// Signature types (`SEGMENT_SIGN_TYPE_*`).
pub mod sign_type {
    /// RSA 2048 (E810, E822/E823).
    pub const RSA2K: u32 = 1;
    /// RSA 3072.
    pub const RSA3K: u32 = 2;
    /// RSA 3072, secure boot block (E830).
    pub const RSA3K_SBB: u32 = 3;
    /// RSA 3072 for the E825.
    pub const RSA3K_E825: u32 = 5;
}

/// `ICE_PKG_SUPP_VER_MAJ`/`MNR`: the package version this driver supports.
pub const SUPPORTED: PkgVer = PkgVer::new(1, 3, 0, 0);
/// `ICE_PKG_FMT_VER_*`: the only package format.
pub const FORMAT: PkgVer = PkgVer::new(1, 0, 0, 0);

/// `struct ice_pkg_ver`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct PkgVer {
    /// Major.
    pub major: u8,
    /// Minor.
    pub minor: u8,
    /// Update.
    pub update: u8,
    /// Draft.
    pub draft: u8,
}

impl PkgVer {
    /// A version.
    #[must_use]
    pub const fn new(major: u8, minor: u8, update: u8, draft: u8) -> Self {
        Self {
            major,
            minor,
            update,
            draft,
        }
    }
    /// Four bytes at `off`.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, off: usize) -> Self {
        let b: [u8; 4] = src.array_at(off);
        Self::new(b[0], b[1], b[2], b[3])
    }
    /// The four wire bytes.
    #[must_use]
    pub const fn bytes(self) -> [u8; 4] {
        [self.major, self.minor, self.update, self.draft]
    }
}

impl core::fmt::Display for PkgVer {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{}.{}.{}.{}",
            self.major, self.minor, self.update, self.draft
        )
    }
}

/// Why a package was refused before anything was sent
/// (`ICE_DDP_PKG_INVALID_FILE`, `_FILE_VERSION_TOO_HIGH`/`_LOW`, `_ERR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PkgError {
    /// Shorter than its header.
    TooShort,
    /// A package format other than 1.0.0.0.
    Format(PkgVer),
    /// No segments.
    NoSegments,
    /// Segment `index`'s header or body runs past the blob.
    Segment {
        /// The segment.
        index: u32,
    },
    /// A table inside segment `index` runs past it.
    Table {
        /// The segment.
        index: u32,
    },
    /// No ice segment for this MAC (`seg_type`).
    NoIceSegment {
        /// The type looked for.
        seg_type: u32,
    },
    /// The ice segment has no metadata section.
    NoMetadata,
    /// The package version is newer than supported.
    TooHigh(PkgVer),
    /// The package version is older than supported.
    TooLow(PkgVer),
    /// The package is signed, but not for this MAC's segment and signature type.
    NoMatchingSignature,
    /// A signing segment names buffers its configuration segment lacks.
    SignedRange {
        /// The signing segment.
        index: u32,
    },
    /// Nothing to send.
    Empty,
    /// A DVM/SVM label names a boost TCAM entry the package lacks
    /// (`ice_find_boost_entry()` finds nothing; Linux would dereference
    /// the `NULL`).
    BoostEntry {
        /// The boost TCAM address.
        addr: u16,
    },
}

impl core::fmt::Display for PkgError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::TooShort => f.write_str("shorter than its header"),
            Self::Format(v) => write!(f, "package format {v}"),
            Self::NoSegments => f.write_str("no segments"),
            Self::Segment { index } => write!(f, "segment {index} outside the package"),
            Self::Table { index } => write!(f, "a table of segment {index} outside it"),
            Self::NoIceSegment { seg_type } => write!(f, "no ice segment of type {seg_type:#x}"),
            Self::NoMetadata => f.write_str("no metadata section"),
            Self::TooHigh(v) => write!(f, "package version {v} newer than {SUPPORTED}"),
            Self::TooLow(v) => write!(f, "package version {v} older than {SUPPORTED}"),
            Self::NoMatchingSignature => f.write_str("no signing segment for this MAC"),
            Self::SignedRange { index } => {
                write!(f, "signing segment {index} names missing buffers")
            }
            Self::Empty => f.write_str("no buffers to download"),
            Self::BoostEntry { addr } => write!(f, "no boost TCAM entry at {addr:#x}"),
        }
    }
}

/// A validated package (`struct ice_pkg_hdr`).
#[derive(Debug, Clone, Copy)]
pub struct Package<'a> {
    bytes: &'a [u8],
    seg_count: u32,
}

/// A segment (`struct ice_generic_seg_hdr` and its body).
#[derive(Debug, Clone, Copy)]
pub struct Segment<'a> {
    /// Index in the package header.
    pub index: u32,
    /// `SEGMENT_TYPE_*`.
    pub seg_type: u32,
    /// Segment format version.
    pub format: PkgVer,
    /// The segment's name (`seg_id`, NUL-padded).
    pub id: [u8; NAME_SIZE],
    /// Header and body.
    pub bytes: &'a [u8],
}

/// A table of 4 KiB buffers (`struct ice_buf_table`).
#[derive(Debug, Clone, Copy)]
pub struct BufTable<'a> {
    bufs: &'a [u8],
    count: u32,
}

impl<'a> BufTable<'a> {
    /// Buffers in the table.
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.count
    }
    /// No buffers?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }
    /// Buffer `i`.
    #[must_use]
    pub fn get(&self, i: u32) -> Option<&'a [u8]> {
        if i >= self.count {
            return None;
        }
        let o = i as usize * BUF_SIZE;
        self.bufs.get(o..o + BUF_SIZE)
    }
}

/// Read a little-endian `u32` from a slice already checked to hold it.
fn le32(b: &[u8], off: usize) -> Option<u32> {
    b.get(off..off + 4)
        .map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// `struct ice_buf_table` at `off` of a segment, checked to fit.
fn buf_table(seg: &[u8], off: usize) -> Option<BufTable<'_>> {
    let count = le32(seg, off)?;
    let start = off.checked_add(4)?;
    let end = (count as usize).checked_mul(BUF_SIZE)?.checked_add(start)?;
    Some(BufTable {
        bufs: seg.get(start..end)?,
        count,
    })
}

impl<'a> Segment<'a> {
    /// The ice segment's buffer table (`ice_find_buf_table()`: past the
    /// device table and the NVM table).
    pub fn ice_buffers(&self) -> Result<BufTable<'a>, PkgError> {
        let bad = PkgError::Table { index: self.index };
        let devs = le32(self.bytes, SEG_HDR_SIZE).ok_or(bad)? as usize;
        let nvm = devs
            .checked_mul(8)
            .and_then(|d| d.checked_add(SEG_HDR_SIZE + 4))
            .ok_or(bad)?;
        let nvms = le32(self.bytes, nvm).ok_or(bad)? as usize;
        let table = nvms
            .checked_mul(4)
            .and_then(|n| n.checked_add(nvm + 4))
            .ok_or(bad)?;
        buf_table(self.bytes, table).ok_or(bad)
    }

    /// A signing segment's fields (`struct ice_sign_seg`).
    pub fn signing(&self) -> Result<SignSegment<'a>, PkgError> {
        let bad = PkgError::Table { index: self.index };
        let w = |i: usize| le32(self.bytes, SEG_HDR_SIZE + 4 * i).ok_or(bad);
        Ok(SignSegment {
            index: self.index,
            seg_id: w(0)?,
            sign_type: w(1)?,
            signed_seg_idx: w(2)?,
            signed_buf_start: w(3)?,
            signed_buf_count: w(4)?,
            flags: w(5)?,
            bufs: buf_table(self.bytes, SIGN_SEG_BUF_TABLE).ok_or(bad)?,
        })
    }
}

/// A signing segment (`struct ice_sign_seg`).
#[derive(Debug, Clone, Copy)]
pub struct SignSegment<'a> {
    /// Index in the package.
    pub index: u32,
    /// The ice segment type it signs for.
    pub seg_id: u32,
    /// `SEGMENT_SIGN_TYPE_*`.
    pub sign_type: u32,
    /// The configuration segment it authorises.
    pub signed_seg_idx: u32,
    /// First authorised buffer there.
    pub signed_buf_start: u32,
    /// How many.
    pub signed_buf_count: u32,
    /// `ICE_SIGN_SEG_FLAGS_*`.
    pub flags: u32,
    /// Its own buffers (the signature).
    pub bufs: BufTable<'a>,
}

impl SignSegment<'_> {
    /// `ice_is_last_sign_seg()`: send the "last" flag after this one.
    #[must_use]
    pub const fn is_last(&self) -> bool {
        self.flags & SIGN_FLAGS_VALID == 0 || self.flags & SIGN_FLAGS_LAST != 0
    }
}

/// `ice_pkg_val_buf()`: a buffer header with a sane section count and
/// data end.
#[must_use]
pub fn buf_valid(buf: &[u8]) -> bool {
    if buf.len() < 4 {
        return false;
    }
    let count = u16::from_le_bytes([buf[0], buf[1]]);
    let end = u16::from_le_bytes([buf[2], buf[3]]);
    SECTIONS.contains(&count) && DATA_END.contains(&end)
}

/// `ice_is_buffer_metadata()`.
#[must_use]
pub fn is_metadata(buf: &[u8]) -> bool {
    le32(buf, 4).is_some_and(|t| t & METADATA_BUF != 0)
}

/// Section entry `i` of a buffer (`struct ice_section_entry`): type,
/// offset, size, if the header has it and it passes
/// `ice_pkg_enum_section()`'s checks.
#[must_use]
pub fn section(buf: &[u8], i: u16) -> Option<(u32, usize, usize)> {
    if !buf_valid(buf) || i >= u16::from_le_bytes([buf[0], buf[1]]) {
        return None;
    }
    let e = 4 + usize::from(i) * 8;
    let ty = le32(buf, e)?;
    let off = u16::from_le_bytes([*buf.get(e + 4)?, *buf.get(e + 5)?]);
    let size = u16::from_le_bytes([*buf.get(e + 6)?, *buf.get(e + 7)?]);
    if !SECT_OFF.contains(&off) || !SECT_SZ.contains(&size) {
        return None;
    }
    let (off, size) = (usize::from(off), usize::from(size));
    (off + size <= BUF_SIZE && off + size <= buf.len()).then_some((ty, off, size))
}

/// The first section of type `ty` in a buffer table
/// (`ice_pkg_enum_section()`'s first match): its bytes.
#[must_use]
pub fn find_section<'a>(bufs: &BufTable<'a>, ty: u32) -> Option<&'a [u8]> {
    for b in 0..bufs.len() {
        let buf = bufs.get(b)?;
        if !buf_valid(buf) {
            // linux: ice_pkg_enum_buf() stops at an invalid buffer
            return None;
        }
        let n = u16::from_le_bytes([buf[0], buf[1]]);
        for i in 0..n {
            let e = 4 + usize::from(i) * 8;
            if le32(buf, e) != Some(ty) {
                continue;
            }
            // linux: a matching entry that fails validation ends the walk
            let (_, off, size) = section(buf, i)?;
            return buf.get(off..off + size);
        }
    }
    None
}

/// Every section of type `ty` in a buffer table, in order
/// (`ice_pkg_enum_section()` called until it returns `NULL`): the walk
/// ends at an invalid buffer or at a matching entry that fails validation.
#[must_use]
pub const fn sections(bufs: BufTable<'_>, ty: u32) -> Sections<'_> {
    Sections {
        bufs,
        ty,
        buf: 0,
        sect: 0,
        done: false,
    }
}

/// The iterator of [`sections`].
#[derive(Debug, Clone)]
pub struct Sections<'a> {
    bufs: BufTable<'a>,
    ty: u32,
    buf: u32,
    sect: u16,
    done: bool,
}

impl<'a> Iterator for Sections<'a> {
    type Item = &'a [u8];
    fn next(&mut self) -> Option<&'a [u8]> {
        while !self.done && self.buf < self.bufs.len() {
            let Some(buf) = self.bufs.get(self.buf).filter(|b| buf_valid(b)) else {
                self.done = true;
                return None;
            };
            let n = u16::from_le_bytes([buf[0], buf[1]]);
            while self.sect < n {
                let i = self.sect;
                self.sect += 1;
                if le32(buf, 4 + usize::from(i) * 8) != Some(self.ty) {
                    continue;
                }
                let Some((_, off, size)) = section(buf, i) else {
                    self.done = true;
                    return None;
                };
                return buf.get(off..off + size);
            }
            self.buf += 1;
            self.sect = 0;
        }
        None
    }
}

/// `struct ice_meta_sect`: the package's version and name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Meta {
    /// Package version.
    pub ver: PkgVer,
    /// Package name (NUL-padded).
    pub name: [u8; SECT_NAME_SIZE],
    /// Track id.
    pub track_id: u32,
}

impl Meta {
    /// Bytes of the section.
    pub const SIZE: usize = 4 + SECT_NAME_SIZE + 4;

    /// Decode a metadata section.
    #[must_use]
    pub fn read(s: &[u8]) -> Option<Self> {
        if s.len() < Self::SIZE {
            return None;
        }
        let mut name = [0u8; SECT_NAME_SIZE];
        name.copy_from_slice(&s[4..4 + SECT_NAME_SIZE]);
        Some(Self {
            ver: PkgVer::read(s, 0),
            name,
            track_id: le32(s, 4 + SECT_NAME_SIZE)?,
        })
    }
}

/// `ice_chk_pkg_version()`.
pub const fn check_version(v: PkgVer) -> Result<(), PkgError> {
    if v.major > SUPPORTED.major || (v.major == SUPPORTED.major && v.minor > SUPPORTED.minor) {
        Err(PkgError::TooHigh(v))
    } else if v.major < SUPPORTED.major || (v.major == SUPPORTED.major && v.minor < SUPPORTED.minor)
    {
        Err(PkgError::TooLow(v))
    } else {
        Ok(())
    }
}

impl<'a> Package<'a> {
    /// `ice_verify_pkg()`: the format version, at least one segment, every
    /// segment's header and body inside the blob.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, PkgError> {
        if bytes.len() < 12 {
            return Err(PkgError::TooShort);
        }
        let fmt = PkgVer::read(bytes, 0);
        if fmt != FORMAT {
            return Err(PkgError::Format(fmt));
        }
        let seg_count = le32(bytes, 4).ok_or(PkgError::TooShort)?;
        if seg_count < 1 {
            return Err(PkgError::NoSegments);
        }
        let table_end = (seg_count as usize)
            .checked_mul(4)
            .and_then(|n| n.checked_add(8))
            .ok_or(PkgError::TooShort)?;
        if bytes.len() < table_end {
            return Err(PkgError::TooShort);
        }
        let p = Self { bytes, seg_count };
        for index in 0..seg_count {
            p.segment(index).ok_or(PkgError::Segment { index })?;
        }
        Ok(p)
    }

    /// Segments in the header.
    #[must_use]
    pub const fn segment_count(&self) -> u32 {
        self.seg_count
    }

    /// Segment `index` (`ice_get_pkg_seg_by_idx()`), checked to fit.
    #[must_use]
    pub fn segment(&self, index: u32) -> Option<Segment<'a>> {
        if index >= self.seg_count {
            return None;
        }
        let off = le32(self.bytes, 8 + 4 * index as usize)? as usize;
        let hdr = self.bytes.get(off..off.checked_add(SEG_HDR_SIZE)?)?;
        let size = le32(hdr, 8)? as usize;
        if size < SEG_HDR_SIZE {
            return None;
        }
        let bytes = self.bytes.get(off..off.checked_add(size)?)?;
        let mut id = [0u8; NAME_SIZE];
        id.copy_from_slice(&hdr[12..12 + NAME_SIZE]);
        Some(Segment {
            index,
            seg_type: le32(hdr, 0)?,
            format: PkgVer::read(hdr, 4),
            id,
            bytes,
        })
    }

    /// The first segment of type `ty` (`ice_find_seg_in_pkg()`).
    #[must_use]
    pub fn find(&self, ty: u32) -> Option<Segment<'a>> {
        (0..self.seg_count)
            .filter_map(|i| self.segment(i))
            .find(|s| s.seg_type == ty)
    }

    /// Does the package carry signing segments (`ice_has_signing_seg()`)?
    #[must_use]
    pub fn is_signed(&self) -> bool {
        self.find(seg_type::SIGNING).is_some()
    }

    /// `ice_init_pkg_info()` and `ice_chk_pkg_version()`: the ice segment
    /// of type `seg_id` and its metadata, with the version checked.
    pub fn info(&self, seg_id: u32) -> Result<(Segment<'a>, Meta), PkgError> {
        let seg = self
            .find(seg_id)
            .ok_or(PkgError::NoIceSegment { seg_type: seg_id })?;
        let bufs = seg.ice_buffers()?;
        let meta = find_section(&bufs, SID_METADATA)
            .and_then(Meta::read)
            .ok_or(PkgError::NoMetadata)?;
        check_version(meta.ver)?;
        Ok((seg, meta))
    }

    fn signing_at(&self, i: u32, seg_id: u32, sign: u32) -> Option<SignSegment<'a>> {
        let s = self.segment(i)?;
        if s.seg_type != seg_type::SIGNING {
            return None;
        }
        let g = s.signing().ok()?;
        (g.seg_id == seg_id && g.sign_type == sign).then_some(g)
    }

    /// The download sequence for a MAC whose ice segment is `seg_id` and
    /// signature type `sign` (`ice_download_pkg()`), validated so the
    /// iteration cannot fail.
    pub fn plan(&self, seg_id: u32, sign: u32) -> Result<Plan<'a>, PkgError> {
        let signed = self.is_signed();
        if signed {
            let mut any = false;
            for i in 0..self.seg_count {
                let Some(g) = self.signing_at(i, seg_id, sign) else {
                    continue;
                };
                any = true;
                if g.signed_buf_count == 0 {
                    continue;
                }
                let conf = self
                    .segment(g.signed_seg_idx)
                    .ok_or(PkgError::SignedRange { index: i })?
                    .ice_buffers()?;
                let end = g.signed_buf_start.checked_add(g.signed_buf_count);
                // linux: start >= buf_count || start + count > buf_count
                if g.signed_buf_start >= conf.len() || end.is_none_or(|e| e > conf.len()) {
                    return Err(PkgError::SignedRange { index: i });
                }
            }
            if !any {
                return Err(PkgError::NoMatchingSignature);
            }
        } else {
            let seg = self
                .find(seg_id)
                .ok_or(PkgError::NoIceSegment { seg_type: seg_id })?;
            let bufs = seg.ice_buffers()?;
            if bufs.is_empty() {
                return Err(PkgError::Empty);
            }
        }
        Ok(Plan {
            pkg: *self,
            seg_id,
            sign,
            signed,
            stage: Stage::Start,
            pending: None,
        })
    }
}

/// One buffer to send with Download Package (`0x0C40`): `last` is
/// `ICE_AQC_DOWNLOAD_PKG_LAST_BUF`.
#[derive(Debug, Clone, Copy)]
pub struct Hunk<'a> {
    /// The 4 KiB buffer.
    pub buf: &'a [u8],
    /// The last buffer of a download.
    pub last: bool,
}

#[derive(Debug, Clone, Copy)]
enum Stage<'a> {
    Start,
    /// Signature buffers of signing segment `seg`, from `i`.
    Sig {
        seg: u32,
        i: u32,
    },
    /// Configuration buffers `i..end` of `bufs`, then (if `flush`) the last flag.
    Conf {
        seg: u32,
        bufs: BufTable<'a>,
        i: u32,
        end: u32,
    },
    /// Send the pending buffer as last, then continue after segment `seg`.
    Flush {
        seg: u32,
    },
    Done,
}

/// The download order (`ice_download_pkg_with_sig_seg()` /
/// `ice_dwnld_cfg_bufs()`): buffers in table order, stopping at the first
/// metadata buffer of each run; a buffer is held back until the next one
/// arrives (`ice_ddp_send_hunk()`), so the final one of a signed group (or
/// of the whole unsigned package) carries the last flag. A signing segment
/// without `ICE_SIGN_SEG_FLAGS_LAST` leaves its final buffer pending for
/// the next group, as Linux does.
#[derive(Debug, Clone)]
pub struct Plan<'a> {
    pkg: Package<'a>,
    seg_id: u32,
    sign: u32,
    signed: bool,
    stage: Stage<'a>,
    pending: Option<&'a [u8]>,
}

enum Raw<'a> {
    Buf(&'a [u8]),
    Flush,
}

impl<'a> Plan<'a> {
    /// Is this the signed flow?
    #[must_use]
    pub const fn is_signed(&self) -> bool {
        self.signed
    }

    /// The first signing segment for us at or after `from`.
    fn next_sig(&self, from: u32) -> Stage<'a> {
        (from..self.pkg.seg_count)
            .find(|&i| self.pkg.signing_at(i, self.seg_id, self.sign).is_some())
            .map_or(Stage::Done, |seg| Stage::Sig { seg, i: 0 })
    }

    fn raw(&mut self) -> Option<Raw<'a>> {
        loop {
            match self.stage {
                Stage::Start => {
                    self.stage = if self.signed {
                        self.next_sig(0)
                    } else {
                        let bufs = self.pkg.find(self.seg_id)?.ice_buffers().ok()?;
                        // linux: "If the first buffer's first section has its
                        // metadata bit set then there are no buffers to be
                        // downloaded": the flush finds nothing pending.
                        Stage::Conf {
                            seg: u32::MAX,
                            bufs,
                            i: 0,
                            end: bufs.len(),
                        }
                    };
                }
                Stage::Sig { seg, i } => {
                    let g = self.pkg.signing_at(seg, self.seg_id, self.sign)?;
                    match g.bufs.get(i).filter(|b| !is_metadata(b)) {
                        Some(b) => {
                            self.stage = Stage::Sig { seg, i: i + 1 };
                            return Some(Raw::Buf(b));
                        }
                        None if g.signed_buf_count == 0 => self.stage = self.next_sig(seg + 1),
                        None => {
                            let bufs = self.pkg.segment(g.signed_seg_idx)?.ice_buffers().ok()?;
                            let start = g.signed_buf_start;
                            self.stage = Stage::Conf {
                                seg,
                                bufs,
                                i: start,
                                end: start + g.signed_buf_count,
                            };
                        }
                    }
                }
                Stage::Conf { seg, bufs, i, end } => {
                    match bufs.get(i).filter(|b| i < end && !is_metadata(b)) {
                        Some(b) => {
                            self.stage = Stage::Conf {
                                seg,
                                bufs,
                                i: i + 1,
                                end,
                            };
                            return Some(Raw::Buf(b));
                        }
                        None if seg == u32::MAX => {
                            self.stage = Stage::Flush { seg };
                        }
                        None => {
                            let last = self
                                .pkg
                                .signing_at(seg, self.seg_id, self.sign)
                                .is_some_and(|g| g.is_last());
                            self.stage = if last {
                                Stage::Flush { seg }
                            } else {
                                self.next_sig(seg + 1)
                            };
                        }
                    }
                }
                Stage::Flush { seg } => {
                    self.stage = if seg == u32::MAX {
                        Stage::Done
                    } else {
                        self.next_sig(seg + 1)
                    };
                    return Some(Raw::Flush);
                }
                Stage::Done => return None,
            }
        }
    }
}

impl<'a> Iterator for Plan<'a> {
    type Item = Hunk<'a>;

    fn next(&mut self) -> Option<Hunk<'a>> {
        loop {
            match self.raw()? {
                Raw::Buf(b) => {
                    if let Some(prev) = self.pending.replace(b) {
                        return Some(Hunk {
                            buf: prev,
                            last: false,
                        });
                    }
                }
                Raw::Flush => {
                    if let Some(prev) = self.pending.take() {
                        return Some(Hunk {
                            buf: prev,
                            last: true,
                        });
                    }
                }
            }
        }
    }
}

/// `struct ice_aqc_get_pkg_info`: one entry of the Get Package Info List
/// response (40 bytes after a 4-byte count).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PkgInfo {
    /// Version.
    pub ver: PkgVer,
    /// Name (NUL-padded).
    pub name: [u8; SECT_NAME_SIZE],
    /// Track id.
    pub track_id: u32,
    /// The package in the NVM.
    pub is_in_nvm: bool,
    /// The active package.
    pub is_active: bool,
    /// Active at boot.
    pub is_active_at_boot: bool,
    /// Modified.
    pub is_modified: bool,
}

impl PkgInfo {
    /// Bytes per entry.
    pub const SIZE: usize = 40;
    /// `ICE_PKG_CNT`: entries Linux asks for.
    pub const COUNT: usize = 4;
    /// Bytes of the response Linux sizes (`struct_size(..., ICE_PKG_CNT)`).
    pub const RESPONSE: usize = 4 + Self::COUNT * Self::SIZE;

    /// Entry `i` of a response.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S, i: usize) -> Self {
        let o = 4 + i * Self::SIZE;
        Self {
            ver: PkgVer::read(src, o),
            name: src.array_at(o + 4),
            track_id: src.u32_at(o + 32),
            is_in_nvm: src.u8_at(o + 36) != 0,
            is_active: src.u8_at(o + 37) != 0,
            is_active_at_boot: src.u8_at(o + 38) != 0,
            is_modified: src.u8_at(o + 39) != 0,
        }
    }

    /// The 40 wire bytes (models).
    #[must_use]
    pub fn encode(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0..4].copy_from_slice(&self.ver.bytes());
        b[4..32].copy_from_slice(&self.name);
        b[32..36].copy_from_slice(&self.track_id.to_le_bytes());
        b[36] = u8::from(self.is_in_nvm);
        b[37] = u8::from(self.is_active);
        b[38] = u8::from(self.is_active_at_boot);
        b[39] = u8::from(self.is_modified);
        b
    }
}

/// The package list a Get Package Info List response holds: up to
/// [`PkgInfo::COUNT`] entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PkgList {
    /// Entries.
    pub entries: [PkgInfo; PkgInfo::COUNT],
    /// How many are valid.
    pub count: usize,
}

impl<'a> IntoIterator for &'a PkgList {
    type Item = &'a PkgInfo;
    type IntoIter = core::slice::Iter<'a, PkgInfo>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

impl PkgList {
    /// Decode a response, clamped to what it holds.
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(src: &S) -> Self {
        let mut l = Self::default();
        if src.len() < 4 {
            return l;
        }
        let n = (src.u32_at(0) as usize)
            .min(PkgInfo::COUNT)
            .min((src.len() - 4) / PkgInfo::SIZE);
        for (i, e) in l.entries.iter_mut().enumerate().take(n) {
            *e = PkgInfo::read(src, i);
        }
        l.count = n;
        l
    }
    /// The valid entries.
    pub fn iter(&self) -> core::slice::Iter<'_, PkgInfo> {
        self.entries[..self.count].iter()
    }
    /// The active package.
    #[must_use]
    pub fn active(&self) -> Option<&PkgInfo> {
        self.iter().find(|p| p.is_active)
    }
    /// The package in the NVM.
    #[must_use]
    pub fn in_nvm(&self) -> Option<&PkgInfo> {
        self.iter().find(|p| p.is_in_nvm)
    }
}

/// `ice_chk_pkg_compat()`'s NVM check: the ice segment's format must match
/// the NVM package's major and not exceed its minor.
#[must_use]
pub fn fw_compatible(seg_format: PkgVer, nvm: Option<&PkgInfo>) -> bool {
    nvm.is_none_or(|n| seg_format.major == n.ver.major && seg_format.minor <= n.ver.minor)
}

/// `enum ice_ddp_state`'s outcomes after a download attempt
/// (`ice_get_ddp_pkg_state()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PkgState {
    /// Downloaded and active (`ICE_DDP_PKG_SUCCESS`).
    Loaded,
    /// The same package was already active (`_SAME_VERSION_ALREADY_LOADED`).
    SameVersionAlreadyLoaded,
    /// A compatible package was already active (`_COMPATIBLE_ALREADY_LOADED`).
    CompatibleAlreadyLoaded,
    /// An unsupported package is active (`_ALREADY_LOADED_NOT_SUPPORTED`).
    AlreadyLoadedNotSupported,
}

impl PkgState {
    /// `ice_is_init_pkg_successful()`.
    #[must_use]
    pub const fn is_usable(self) -> bool {
        !matches!(self, Self::AlreadyLoadedNotSupported)
    }
}

/// `ice_get_ddp_pkg_state()`: compare what we offered with what firmware
/// reports active.
#[must_use]
pub fn pkg_state(ours: &Meta, active: &PkgInfo, already_loaded: bool) -> PkgState {
    if ours.ver == active.ver && ours.name == active.name {
        if already_loaded {
            PkgState::SameVersionAlreadyLoaded
        } else {
            PkgState::Loaded
        }
    } else if active.ver.major != SUPPORTED.major || active.ver.minor != SUPPORTED.minor {
        PkgState::AlreadyLoadedNotSupported
    } else {
        PkgState::CompatibleAlreadyLoaded
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    /// A buffer with one section of type `ty` and `payload`.
    fn buffer(ty: u32, payload: &[u8]) -> Vec<u8> {
        let mut b = vec![0u8; BUF_SIZE];
        b[0..2].copy_from_slice(&1u16.to_le_bytes());
        let off = 12u16;
        b[2..4].copy_from_slice(&(off + payload.len() as u16).to_le_bytes());
        b[4..8].copy_from_slice(&ty.to_le_bytes());
        b[8..10].copy_from_slice(&off.to_le_bytes());
        b[10..12].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        b[12..12 + payload.len()].copy_from_slice(payload);
        b
    }

    fn seg_hdr(ty: u32, body: usize) -> Vec<u8> {
        let mut h = vec![0u8; SEG_HDR_SIZE];
        h[0..4].copy_from_slice(&ty.to_le_bytes());
        h[4..8].copy_from_slice(&[1, 0, 0, 0]);
        h[8..12].copy_from_slice(&((SEG_HDR_SIZE + body) as u32).to_le_bytes());
        h[12..15].copy_from_slice(b"ice");
        h
    }

    fn ice_seg(ty: u32, bufs: &[Vec<u8>]) -> Vec<u8> {
        let mut body = Vec::new();
        body.extend_from_slice(&1u32.to_le_bytes()); // one device
        body.extend_from_slice(&[0u8; 8]);
        body.extend_from_slice(&0u32.to_le_bytes()); // no NVM versions
        body.extend_from_slice(&(bufs.len() as u32).to_le_bytes());
        for b in bufs {
            body.extend_from_slice(b);
        }
        let mut s = seg_hdr(ty, body.len());
        s.extend_from_slice(&body);
        s
    }

    fn sign_seg(
        seg_id: u32,
        sign: u32,
        conf: u32,
        start: u32,
        count: u32,
        flags: u32,
        bufs: &[Vec<u8>],
    ) -> Vec<u8> {
        let mut body = Vec::new();
        for w in [seg_id, sign, conf, start, count, flags] {
            body.extend_from_slice(&w.to_le_bytes());
        }
        body.extend_from_slice(&[0u8; 40]);
        body.extend_from_slice(&(bufs.len() as u32).to_le_bytes());
        for b in bufs {
            body.extend_from_slice(b);
        }
        let mut s = seg_hdr(seg_type::SIGNING, body.len());
        s.extend_from_slice(&body);
        s
    }

    fn package(segs: &[Vec<u8>]) -> Vec<u8> {
        let mut p = vec![1, 0, 0, 0];
        p.extend_from_slice(&(segs.len() as u32).to_le_bytes());
        let mut off = 8 + 4 * segs.len();
        for s in segs {
            p.extend_from_slice(&(off as u32).to_le_bytes());
            off += s.len();
        }
        for s in segs {
            p.extend_from_slice(s);
        }
        p
    }

    fn meta(ver: PkgVer) -> Vec<u8> {
        let mut m = ver.bytes().to_vec();
        let mut name = [0u8; SECT_NAME_SIZE];
        name[..15].copy_from_slice(b"ICE OS Default ");
        m.extend_from_slice(&name);
        m.extend_from_slice(&0x00C0_FFEE_u32.to_le_bytes());
        m
    }

    #[test]
    fn unsigned_package_downloads_until_metadata() {
        let bufs = vec![
            buffer(SID_METADATA, &meta(PkgVer::new(1, 3, 36, 0))),
            buffer(10, &[1, 2, 3]),
            buffer(METADATA_BUF | 0x10, &[9]),
            buffer(11, &[4]),
        ];
        let p = package(&[ice_seg(seg_type::ICE_E810, &bufs)]);
        let pkg = Package::parse(&p).unwrap();
        let (seg, m) = pkg.info(seg_type::ICE_E810).unwrap();
        assert_eq!(m.ver, PkgVer::new(1, 3, 36, 0));
        assert_eq!(seg.seg_type, seg_type::ICE_E810);
        let hunks: Vec<_> = pkg
            .plan(seg_type::ICE_E810, sign_type::RSA2K)
            .unwrap()
            .collect();
        assert_eq!(hunks.len(), 2);
        assert!(!hunks[0].last && hunks[1].last);
        assert_eq!(hunks[1].buf[12..15], [1, 2, 3]);
        assert!(matches!(
            pkg.info(seg_type::ICE_E830),
            Err(PkgError::NoIceSegment { .. })
        ));
    }

    #[test]
    fn signed_package_follows_the_hunk_sender() {
        let conf = ice_seg(
            seg_type::ICE_E810,
            &[
                buffer(SID_METADATA, &meta(PkgVer::new(1, 3, 0, 0))),
                buffer(20, &[1]),
                buffer(21, &[2]),
            ],
        );
        let sig_a = sign_seg(
            seg_type::ICE_E810,
            sign_type::RSA2K,
            0,
            0,
            2,
            SIGN_FLAGS_VALID,
            &[buffer(30, &[3])],
        );
        let sig_b = sign_seg(
            seg_type::ICE_E810,
            sign_type::RSA2K,
            0,
            2,
            1,
            SIGN_FLAGS_VALID | SIGN_FLAGS_LAST,
            &[buffer(31, &[4])],
        );
        let other = sign_seg(
            seg_type::ICE_E830,
            sign_type::RSA3K_SBB,
            0,
            0,
            1,
            0,
            &[buffer(32, &[5])],
        );
        let p = package(&[conf, sig_a, other, sig_b]);
        let pkg = Package::parse(&p).unwrap();
        assert!(pkg.is_signed());
        let hunks: Vec<_> = pkg
            .plan(seg_type::ICE_E810, sign_type::RSA2K)
            .unwrap()
            .collect();
        let tys: Vec<u32> = hunks
            .iter()
            .map(|h| u32::from_le_bytes(h.buf[4..8].try_into().unwrap()))
            .collect();
        // sig a, conf 0..2, (no flush: not last), sig b, conf 2, flush
        assert_eq!(tys, [30, SID_METADATA, 20, 31, 21]);
        assert_eq!(hunks.iter().filter(|h| h.last).count(), 1);
        assert!(hunks.last().unwrap().last);
        assert!(matches!(
            pkg.plan(seg_type::ICE_E810, sign_type::RSA3K),
            Err(PkgError::NoMatchingSignature)
        ));
    }

    #[test]
    fn bad_packages_are_refused() {
        assert_eq!(Package::parse(&[1, 0, 0]).unwrap_err(), PkgError::TooShort);
        assert!(matches!(
            Package::parse(&[2, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]),
            Err(PkgError::Format(_))
        ));
        assert_eq!(
            Package::parse(&[1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap_err(),
            PkgError::NoSegments
        );
        let mut p = package(&[ice_seg(seg_type::ICE_E810, &[buffer(1, &meta(SUPPORTED))])]);
        p.truncate(p.len() - 1);
        assert_eq!(
            Package::parse(&p).unwrap_err(),
            PkgError::Segment { index: 0 }
        );
        let old = package(&[ice_seg(
            seg_type::ICE_E810,
            &[buffer(1, &meta(PkgVer::new(1, 2, 0, 0)))],
        )]);
        assert!(matches!(
            Package::parse(&old).unwrap().info(seg_type::ICE_E810),
            Err(PkgError::TooLow(_))
        ));
    }

    #[test]
    fn state_follows_ice_get_ddp_pkg_state() {
        let m = Meta::read(&meta(PkgVer::new(1, 3, 36, 0))).unwrap();
        let mut active = PkgInfo {
            ver: m.ver,
            name: m.name,
            is_active: true,
            ..PkgInfo::default()
        };
        assert_eq!(pkg_state(&m, &active, false), PkgState::Loaded);
        assert_eq!(
            pkg_state(&m, &active, true),
            PkgState::SameVersionAlreadyLoaded
        );
        active.ver = PkgVer::new(1, 3, 30, 0);
        assert_eq!(
            pkg_state(&m, &active, true),
            PkgState::CompatibleAlreadyLoaded
        );
        active.ver = PkgVer::new(1, 2, 0, 0);
        assert!(!pkg_state(&m, &active, true).is_usable());
        let l = PkgList::read(
            &[
                &2u32.to_le_bytes()[..],
                &active.encode(),
                &PkgInfo {
                    is_in_nvm: true,
                    ..active
                }
                .encode(),
            ]
            .concat()[..],
        );
        assert_eq!(l.count, 2);
        assert!(l.in_nvm().is_some() && l.active().is_some());
        assert!(fw_compatible(PkgVer::new(1, 2, 0, 0), l.in_nvm()));
        assert!(!fw_compatible(PkgVer::new(1, 3, 0, 0), l.in_nvm()));
    }

    proptest! {
        /// Parsing arbitrary bytes never panics, and whatever parses plans
        /// without panicking and yields only whole buffers.
        #[test]
        fn arbitrary_blobs_are_safe(mut bytes in proptest::collection::vec(any::<u8>(), 0..400), segs in 0u32..4) {
            if bytes.len() >= 8 {
                bytes[0..4].copy_from_slice(&[1, 0, 0, 0]);
                bytes[4..8].copy_from_slice(&segs.to_le_bytes());
            }
            if let Ok(p) = Package::parse(&bytes) {
                let _ = p.info(seg_type::ICE_E810);
                if let Ok(plan) = p.plan(seg_type::ICE_E810, sign_type::RSA2K) {
                    for h in plan.take(64) {
                        prop_assert_eq!(h.buf.len(), BUF_SIZE);
                    }
                }
            }
        }

        /// An unsigned package of n plain buffers then metadata sends
        /// exactly the n, the last flagged.
        #[test]
        fn unsigned_sends_every_plain_buffer(n in 1usize..6, trailing in 0usize..3) {
            let mut bufs: Vec<Vec<u8>> = (0..n).map(|i| buffer(100 + i as u32, &[i as u8])).collect();
            for _ in 0..trailing {
                bufs.push(buffer(METADATA_BUF | 0x18, &[0]));
            }
            let p = package(&[ice_seg(seg_type::ICE_E830, &bufs)]);
            let hunks: Vec<_> = Package::parse(&p).unwrap().plan(seg_type::ICE_E830, sign_type::RSA3K_SBB).unwrap().collect();
            prop_assert_eq!(hunks.len(), n);
            for (i, h) in hunks.iter().enumerate() {
                prop_assert_eq!(h.last, i + 1 == n);
                prop_assert_eq!(h.buf[12], i as u8);
            }
        }
    }
}
