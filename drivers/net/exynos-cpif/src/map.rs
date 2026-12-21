//! Validated offsets in the shared IPC window.
//!
//! linux: link_device.c link_device_create, link_load_cp_image,
//! link_device_memory_legacy.c create_legacy_link.
use crate::{Invalid, Result, TimeWords, status::HANDOVER};

/// Fixed word containing the current protocol magic.
pub const MAGIC: u32 = 0;
/// Fixed AP access word.
pub const ACCESS: u32 = 4;

/// Offset and byte count in the IPC buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    /// Byte offset.
    pub offset: u32,
    /// Byte count.
    pub bytes: u32,
}
impl Region {
    fn end(self) -> Result<u32> {
        if self.bytes == 0 {
            return Err(Invalid::Layout.into());
        }
        Ok(self.offset.checked_add(self.bytes).ok_or(Invalid::Layout)?)
    }
    /// Range within this area. Empty requests are invalid.
    pub fn check(self, offset: u32, bytes: usize) -> Result<usize> {
        self.end()?;
        if bytes == 0 || offset >= self.bytes || bytes > (self.bytes - offset) as usize {
            return Err(Invalid::Length(bytes).into());
        }
        Ok((self.offset + offset) as usize)
    }
}

/// A table base optionally published through an indirect word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pointer {
    /// Where to write the base during preparation.
    pub word: Option<u32>,
    /// Table byte offset.
    pub base: u32,
}

/// One legacy queue pair. All offsets are IPC-relative.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pair {
    /// TX head, TX tail, RX head and RX tail, four adjacent words.
    pub cursors: u32,
    /// TX bytes followed immediately by RX bytes.
    pub buffers: u32,
    /// TX ring length. One byte is reserved.
    pub tx: u32,
    /// RX ring length. One byte is reserved.
    pub rx: u32,
}

/// Control messages. Each offset is relative to [`Self::table`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Words {
    /// Shared base, zero for absolute offsets.
    pub table: Pointer,
    /// Host-to-modem IRQ word.
    pub ap_message: u32,
    /// Modem-to-host IRQ word.
    pub cp_message: u32,
    /// AP united status.
    pub ap_status: u32,
    /// CP united status.
    pub cp_status: u32,
    /// Kernel time fields.
    pub time: TimeWords,
    /// Optional handover information.
    pub handover: Option<u32>,
}
impl Words {
    /// Resolve a relative offset without wrapping.
    pub fn resolve(self, offset: u32) -> Result<u32> {
        self.table
            .base
            .checked_add(offset)
            .ok_or(Invalid::Layout.into())
    }
}

/// Host integration data for a single IPC memory region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Map {
    /// Formatted service queue.
    pub fmt: Pair,
    /// Default raw queue.
    pub raw: Pair,
    /// Optional priority raw queue.
    pub priority: Option<Pair>,
    /// IRQ and status block.
    pub words: Words,
    /// Two alternating AP/CP pairs of 32-bit capability words.
    pub capabilities: Option<Pointer>,
    /// Shared reset information area, table and byte count.
    pub srinfo: Option<(Pointer, u32)>,
    /// Boot status from the CP.
    pub indicator: Option<u32>,
    /// Length-prefixed CP boot log.
    pub log: Option<Region>,
}
struct Areas {
    end: u32,
    filled: usize,
    used: [Region; 24],
}
impl Areas {
    fn new(end: u32) -> Self {
        Self {
            end,
            filled: 0,
            used: [Region {
                offset: 0,
                bytes: 0,
            }; 24],
        }
    }
    fn add(&mut self, r: Region) -> Result<()> {
        let end = r.end()?;
        if !r.offset.is_multiple_of(4)
            || end > self.end
            || self.used[..self.filled]
                .iter()
                .any(|p| p.offset < end && r.offset < p.offset + p.bytes)
        {
            return Err(Invalid::Layout.into());
        }
        *self.used.get_mut(self.filled).ok_or(Invalid::Layout)? = r;
        self.filled += 1;
        Ok(())
    }
    fn word(&mut self, offset: u32) -> Result<()> {
        self.add(Region { offset, bytes: 4 })
    }
}
impl Map {
    pub(crate) fn tables(self) -> impl Iterator<Item = Pointer> {
        [
            Some(self.words.table),
            self.capabilities,
            self.srinfo.map(|(p, _)| p),
        ]
        .into_iter()
        .flatten()
    }
    pub(crate) fn pairs(self) -> impl Iterator<Item = Pair> {
        [Some(self.fmt), Some(self.raw), self.priority]
            .into_iter()
            .flatten()
    }
    fn controls(self, bound: u32) -> Result<Areas> {
        let mut a = Areas::new(bound);
        a.add(Region {
            offset: MAGIC,
            bytes: 8,
        })?;
        for p in self.tables() {
            if !p.base.is_multiple_of(4) || p.base >= bound {
                return Err(Invalid::Layout.into());
            }
            if let Some(word) = p.word {
                a.word(word)?;
            }
        }
        if let Some(p) = self.capabilities {
            a.add(Region {
                offset: p.base,
                bytes: 16,
            })?;
        }
        if let Some((p, bytes)) = self.srinfo {
            a.add(Region {
                offset: p.base,
                bytes,
            })?;
        }
        if let Some(off) = self.indicator {
            a.word(off)?;
        }
        if let Some(r) = self.log {
            if r.bytes <= 4 {
                return Err(Invalid::Layout.into());
            }
            a.add(r)?;
        }
        let w = self.words;
        for off in [w.ap_message, w.cp_message, w.ap_status, w.cp_status] {
            a.word(w.resolve(off)?)?;
        }
        for off in w.time.offsets()?.into_iter().flatten() {
            a.word(w.resolve(off)?)?;
        }
        if let Some(off) = w.handover {
            a.add(Region {
                offset: w.resolve(off)?,
                bytes: HANDOVER as u32,
            })?;
        }
        for p in self.pairs() {
            a.add(Region {
                offset: p.cursors,
                bytes: 16,
            })?;
        }
        Ok(a)
    }
    /// Validate every pair, pointer, table and relative word before I/O.
    pub fn validate(self, bound: u32) -> Result<()> {
        let mut a = self.controls(bound)?;
        for p in self.pairs() {
            if p.tx <= 1 || p.rx <= 1 {
                return Err(Invalid::Layout.into());
            }
            a.add(Region {
                offset: p.buffers,
                bytes: p.tx.checked_add(p.rx).ok_or(Invalid::Layout)?,
            })?;
        }
        Ok(())
    }
    /// Staging storage reused from the idle legacy rings. Round the
    /// raw offset up to 64 KiB and protect all live control areas.
    pub fn image(self, bound: u32, bytes: u32) -> Result<Region> {
        let offset = self
            .raw
            .buffers
            .checked_add(0xffff)
            .ok_or(Invalid::Layout)?
            & !0xffff;
        let r = Region { offset, bytes };
        self.controls(bound)?.add(r)?;
        Ok(r)
    }
}
