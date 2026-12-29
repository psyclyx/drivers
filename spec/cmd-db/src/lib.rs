//! Qualcomm RPMh command database.
//!
//! The always-on processor leaves a table in reserved memory that maps
//! eight-character resource names to the addresses its accelerators
//! listen on, with per-resource auxiliary data. [`Db`] reads that table
//! from any [`ByteSource`]. [`accelerator`] and [`same_resource`] decode
//! the addresses themselves.
//!
//! linux: drivers/soc/qcom/cmd-db.c. The table never changes after boot.
//! Every offset in it is checked against the mapping before it is used.
#![no_std]
#![cfg_attr(kani, feature(ascii_char))]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod aux;
#[cfg(kani)]
mod proofs;
use hw::ByteSource;

/// linux: struct cmd_db_header up to `data`.
pub const HEADER: usize = 8 + SLAVES * SLAVE + 8;
/// linux: MAX_SLV_ID.
pub const SLAVES: usize = 8;
/// linux: struct rsc_hdr.
pub const SLAVE: usize = 16;
/// linux: struct entry_header.
pub const ENTRY: usize = 24;
/// linux: CMD_DB_MAGIC.
pub const MAGIC: [u8; 4] = [0xdb, 0x30, 0x03, 0x0c];
/// linux: CMD_DB_STANDALONE_MASK in the reserved word.
const STANDALONE: u32 = 1;

/// Hardware accelerator behind a resource. linux: enum cmd_db_hw_type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Accelerator {
    /// Rail and clock levels.
    Arc = 3,
    /// Voltage regulators and clock buffers.
    Vrm = 4,
    /// Bus clock managers.
    Bcm = 5,
}

/// The accelerator that owns an address, or `None` for a slave this table
/// does not name. linux: cmd_db_read_slave_id.
#[inline]
#[must_use]
pub const fn accelerator(addr: u32) -> Option<Accelerator> {
    match addr >> 16 & 7 {
        3 => Some(Accelerator::Arc),
        4 => Some(Accelerator::Vrm),
        5 => Some(Accelerator::Bcm),
        _ => None,
    }
}

/// Whether two addresses belong to one resource. A VRM resource spans
/// several consecutive words. linux: cmd_db_match_resource_addr.
#[inline]
#[must_use]
pub const fn same_resource(a: u32, b: u32) -> bool {
    a == b || a >> 16 & 0xf == Accelerator::Vrm as u32 && a >> 4 & 0xffff == b >> 4 & 0xffff
}

/// Resource name padded with zeroes to eight bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Name(pub [u8; 8]);
impl Name {
    /// Pad a name. Longer names have no entry in the table and yield `None`.
    #[must_use]
    pub const fn new(s: &str) -> Option<Self> {
        let s = s.as_bytes();
        if s.is_empty() || s.len() > 8 {
            return None;
        }
        let mut out = [0; 8];
        let mut i = 0;
        while i < s.len() {
            out[i] = s[i];
            i += 1;
        }
        Some(Self(out))
    }
}

/// One resource.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry {
    /// Name as stored.
    pub name: Name,
    /// Accelerator address, never zero.
    pub addr: u32,
    /// Absolute offset of the auxiliary data in the mapping.
    aux: usize,
    len: usize,
}
impl Entry {
    /// Auxiliary data length in bytes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }
    /// No auxiliary data.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Header of one accelerator's resources.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slave {
    /// Accelerator number.
    pub id: u16,
    /// Interface version, major in the high byte.
    pub version: u16,
    /// Number of resources.
    pub count: u16,
    entries: usize,
    data: usize,
}

/// A checked view of the table.
#[derive(Clone, Copy, Debug)]
pub struct Db<B>(B);

impl<B: ByteSource> Db<B> {
    /// Check the magic. linux: cmd_db_magic_matches.
    pub fn new(bytes: B) -> Option<Self> {
        (bytes.len() >= HEADER && bytes.array_at::<4>(4) == MAGIC).then_some(Self(bytes))
    }
    /// The RPMh accelerators are absent: requests must not be sent.
    /// linux: cmd_db_is_standalone.
    pub fn standalone(&self) -> bool {
        self.0.u32_at(HEADER - 4) & STANDALONE != 0
    }
    /// Header `i`. The list ends at the first zero identifier.
    pub fn slave(&self, i: usize) -> Option<Slave> {
        if i >= SLAVES {
            return None;
        }
        let o = 8 + i * SLAVE;
        let id = self.0.u16_at(o);
        (id != 0).then(|| Slave {
            id,
            entries: HEADER + usize::from(self.0.u16_at(o + 2)),
            data: HEADER + usize::from(self.0.u16_at(o + 4)),
            count: self.0.u16_at(o + 6),
            version: self.0.u16_at(o + 8),
        })
    }
    /// All accelerators in table order.
    pub fn slaves(&self) -> impl Iterator<Item = Slave> + '_ {
        (0..SLAVES).map_while(|i| self.slave(i))
    }
    /// Resource `i` of an accelerator. `None` past the end, for an entry
    /// outside the mapping and for one without an address.
    pub fn entry(&self, s: Slave, i: u16) -> Option<Entry> {
        if i >= s.count {
            return None;
        }
        let o = s.entries + usize::from(i) * ENTRY;
        if o + ENTRY > self.0.len() {
            return None;
        }
        let e = Entry {
            name: Name(self.0.array_at(o)),
            addr: self.0.u32_at(o + 16),
            len: usize::from(self.0.u16_at(o + 20)),
            aux: s.data + usize::from(self.0.u16_at(o + 22)),
        };
        (e.addr != 0 && (e.len == 0 || e.aux + e.len <= self.0.len())).then_some(e)
    }
    /// Look a resource up. linux: cmd_db_get_header, cmd_db_read_addr.
    pub fn find(&self, name: Name) -> Option<Entry> {
        self.slaves().find_map(|s| {
            (0..s.count)
                .filter_map(|i| self.entry(s, i))
                .find(|e| e.name == name)
        })
    }
    /// Look a resource up by its unpadded name.
    pub fn get(&self, name: &str) -> Option<Entry> {
        self.find(Name::new(name)?)
    }
    /// Copy as much auxiliary data as fits. Returns the bytes copied.
    /// linux: cmd_db_read_aux_data.
    pub fn read(&self, e: &Entry, out: &mut [u8]) -> usize {
        let n = e.len.min(out.len());
        if n != 0 {
            self.0.read_into(e.aux, &mut out[..n]);
        }
        n
    }
    /// Byte source behind the view.
    pub fn into_inner(self) -> B {
        self.0
    }
}
