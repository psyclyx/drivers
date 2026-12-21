//! Firmware minidump ABI. linux: minidump_private.h and msm_minidump.c.
use super::Config;
use crate::{Invalid, Result, Slot};
use hw::{BusAddr, Segment};

/// SBL_MINIDUMP_SMEM_ID.
pub const ITEM: u16 = 602;
/// sizeof(md_global_toc), with ten naturally aligned subsystem entries.
pub const TOC: usize = 16 + 10 * 32;
/// Start of the HLOS subsystem entry (slot zero).
pub const HOST: usize = 16;
/// In-use flag in the host's subsystem entry.
pub const INIT: usize = HOST;
/// Enable marker.
pub const ENABLE: usize = HOST + 4;
/// Encryption progress.
pub const STATUS: usize = HOST + 8;
/// Firmware encryption requirement.
pub const POLICY: usize = HOST + 12;
/// Region count, including KELF_HEADER.
pub const COUNT: usize = HOST + 16;
/// Address of the contiguous md_ss_region array.
pub const BASE: usize = HOST + 24;
/// Bytes per md_ss_region.
pub const REGION: usize = 40;
/// MD_REVISION.
pub const REVISION: u32 = 1;
/// MD_SS_ENABLED.
pub const ENABLED: u32 = u32::from_be_bytes(*b"ENBL");
/// MD_SS_DISABLED.
pub const DISABLED: u32 = u32::from_be_bytes(*b"DSBL");
/// MD_REGION_VALID.
pub const VALID: u32 = u32::from_be_bytes(*b"VALI");
/// MD_SS_ENCR_REQ.
pub const REQUIRED: u32 = u32::from_be_bytes(*b"\0YES");
/// MD_SS_ENCR_NOTREQ.
pub const NOT_REQUIRED: u32 = u32::from_be_bytes(*b"\0\0NR");
/// MD_SS_ENCR_NONE.
pub const NONE: u32 = u32::from_be_bytes(*b"NONE");
/// MD_SS_ENCR_DONE.
pub const DONE: u32 = u32::from_be_bytes(*b"DONE");
/// MD_SS_ENCR_START.
pub const START: u32 = u32::from_be_bytes(*b"STRT");
/// Maximum client name bytes plus NUL in md_region.
pub const NAME: usize = 12;
/// ELF header entry identifying the next buffer.
pub const ELF: &[u8] = b"KELF_HEADER";
pub(super) const EH: usize = 64;
pub(super) const SH: usize = 64;
pub(super) const PH: usize = 56;
pub(super) const STRIDE: usize = 16;

/// A client name accepted by both md_region and md_ss_region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Name([u8; NAME]);
impl Name {
    /// Reject truncation, embedded terminators and the header name.
    pub fn new(text: &str) -> Result<Self> {
        if text.is_empty()
            || text.len() >= NAME
            || text.as_bytes().contains(&0)
            || text.as_bytes() == ELF
        {
            return Err(Invalid::Name.into());
        }
        let mut name = [0; NAME];
        name[..text.len()].copy_from_slice(text.as_bytes());
        Ok(Self(name))
    }
    /// Linux's KMDT0x%X fallback. Larger IDs require a short explicit name.
    pub fn client(id: u32) -> Result<Self> {
        const HEX: &[u8; 16] = b"0123456789ABCDEF";
        let digits = (32 - id.leading_zeros()).div_ceil(4).max(1) as usize;
        if digits > 5 {
            return Err(Invalid::Name.into());
        }
        let mut name = [0; NAME];
        name[..6].copy_from_slice(b"KMDT0x");
        for i in 0..digits {
            name[6 + i] = HEX[((id >> ((digits - i - 1) * 4)) & 15) as usize];
        }
        Ok(Self(name))
    }
    /// Name bytes excluding the terminator.
    pub fn bytes(&self) -> &[u8] {
        &self.0[..self.0.iter().position(|&x| x == 0).unwrap_or(NAME)]
    }
}
/// One caller-authorized region kept pinned through withdrawal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Unique firmware and ELF identifier.
    pub name: Name,
    /// Host virtual address in the ELF metadata.
    pub virtual_addr: u64,
    /// Physical extent authorized for capture.
    pub payload: Segment,
}

impl Entry {
    /// Describe a V2 slot using the short client name when possible.
    /// Use the client ID for long names so distinct suffixes survive.
    pub fn slot(slot: Slot<'_>, virtual_addr: u64) -> Result<Self> {
        let name = if slot.record.name.is_empty() || slot.record.name.len() >= NAME {
            Name::client(slot.record.id)?
        } else {
            Name::new(slot.record.name)?
        };
        Ok(Self {
            name,
            virtual_addr,
            payload: slot.payload,
        })
    }
}
/// Firmware registration metadata area and its embedded ELF64 header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// ELF offset after the full region array.
    pub elf: usize,
    /// Program table offset relative to ELF.
    pub programs: usize,
    /// String table offset relative to ELF.
    pub strings: usize,
    /// Banner offset relative to ELF.
    pub banner: usize,
    /// Length of the ELF header record including the banner.
    pub header: usize,
    /// Total reservation length.
    pub bytes: usize,
    /// Maximum user records without table overlap.
    pub capacity: usize,
}

impl Layout {
    /// Use the Linux offsets, accounting for four initial section entries.
    /// Do not let the last sections overlap the program header table.
    pub fn new(slots: u16, banner_len: usize) -> Result<Self> {
        let n = usize::from(slots);
        if n < 4 || banner_len == 0 || banner_len >= STRIDE * n {
            return Err(Invalid::Size.into());
        }
        let elf = REGION * n;
        let programs = EH + SH * n;
        let strings = programs + PH * n;
        let banner = strings + STRIDE * n;
        // linux: msm_minidump_add_header reserves four extra pairs.
        let header = (banner + banner_len + 1 + 4 * (SH + PH)).next_multiple_of(4);
        Ok(Self {
            elf,
            programs,
            strings,
            banner,
            header,
            bytes: elf + header,
            capacity: n - 4,
        })
    }
    pub(super) fn check(self, base: BusAddr, cfg: Config<'_>, entries: &[Entry]) -> Result<()> {
        if entries.len() > self.capacity {
            return Err(Invalid::Capacity.into());
        }
        let meta = range(base.0, self.bytes as u64)?;
        let banner = range(cfg.banner_physical.0, (cfg.banner.len() + 1) as u64)?;
        range(cfg.banner_virtual, (cfg.banner.len() + 1) as u64)?;
        if cfg.table_virtual == 0 || cfg.banner.as_bytes().contains(&0) {
            return Err(Invalid::Address.into());
        }
        if overlaps(&meta, &banner) {
            return Err(Invalid::Overlap.into());
        }
        for (i, e) in entries.iter().enumerate() {
            let n = u64::from(e.payload.len);
            if n == 0 || n % 4 != 0 {
                return Err(Invalid::Size.into());
            }
            let span = range(e.payload.addr.0, n)?;
            range(e.virtual_addr, n)?;
            if overlaps(&span, &meta)
                || overlaps(&span, &banner)
                || entries[..i].iter().any(|other| {
                    other.name == e.name
                        || overlaps(&span, &(other.payload.addr.0..other.payload.end()))
                })
            {
                return Err(Invalid::Overlap.into());
            }
        }
        Ok(())
    }
}
fn range(base: u64, size: u64) -> Result<core::ops::Range<u64>> {
    if base == 0 {
        return Err(Invalid::Address.into());
    }
    Ok(base..base.checked_add(size).ok_or(Invalid::Address)?)
}
fn overlaps(a: &core::ops::Range<u64>, b: &core::ops::Range<u64>) -> bool {
    a.start < b.end && b.start < a.end
}
