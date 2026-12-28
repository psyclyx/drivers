//! Lend, share and accept memory.
use crate::{Vmid, Writer, half, long, word};

/// `MEM_DONATE`.
pub const DONATE: u32 = 0x5100_0010;
/// `MEM_ACCEPT`.
pub const ACCEPT: u32 = 0x5100_0011;
/// `MEM_LEND`.
pub const LEND: u32 = 0x5100_0012;
/// `MEM_SHARE`.
pub const SHARE: u32 = 0x5100_0013;
/// `MEM_RELEASE`.
pub const RELEASE: u32 = 0x5100_0014;
/// `MEM_RECLAIM`.
pub const RECLAIM: u32 = 0x5100_0015;
/// `MEM_NOTIFY`.
pub const NOTIFY: u32 = 0x5100_0017;
/// `MEM_APPEND`.
pub const APPEND: u32 = 0x5100_0018;
/// `MEM_QCOM_LOOKUP_SGL`.
pub const LOOKUP: u32 = 0x5100_001a;
/// Most ranges in one call. linux: `GH_RM_MEM_MAX_SGL_ENTRIES`.
pub const MAX_RANGES: usize = 512;

/// Tag of the pin controller in [`notify`]. linux: enum
/// `gh_mem_notifier_tag`.
pub const TAG_PINS: u32 = 3;
/// Tag of the mem-buf service.
pub const TAG_MEM_BUF: u32 = 8;

/// Execute permission.
pub const EXECUTE: u8 = 1;
/// Write permission.
pub const WRITE: u8 = 2;
/// Read permission.
pub const READ: u8 = 4;

/// Who keeps access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Transfer {
    /// The owner changes.
    Donate,
    /// The owner loses access until it reclaims the memory.
    Lend,
    /// The owner keeps access.
    Share,
}
impl Transfer {
    /// The call that does it.
    pub const fn call(self) -> u32 {
        match self {
            Self::Donate => DONATE,
            Self::Lend => LEND,
            Self::Share => SHARE,
        }
    }
    /// Decode the field of an event.
    pub const fn from_raw(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Donate),
            1 => Some(Self::Lend),
            2 => Some(Self::Share),
            _ => None,
        }
    }
}
/// What one machine may do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// The machine.
    pub vmid: Vmid,
    /// [`READ`], [`WRITE`] and [`EXECUTE`].
    pub rights: u8,
}
/// Intermediate physical addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// First byte.
    pub base: u64,
    /// Bytes.
    pub size: u64,
}
/// Memory attribute for one machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attribute {
    /// The attribute as the hypervisor defines it.
    pub value: u16,
    /// The machine.
    pub vmid: Vmid,
}
/// Memory for other machines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parcel<'a> {
    /// Device registers and not DRAM.
    pub io: bool,
    /// Name that the users of the memory agree on.
    pub label: u32,
    /// All machines with access.
    pub access: &'a [Access],
    /// Where it is.
    pub ranges: &'a [Range],
    /// Attributes, usually none.
    pub attributes: &'a [Attribute],
}
fn access(w: &mut Writer<'_>, list: &[Access]) {
    w.word(list.len() as u32);
    for a in list {
        w.half(a.vmid).bytes(&[a.rights, 0]);
    }
}
fn ranges(w: &mut Writer<'_>, list: &[Range], other: Vmid) {
    w.half(list.len() as u16).half(other);
    for r in list {
        w.long(r.base).long(r.size);
    }
}
fn attributes(w: &mut Writer<'_>, list: &[Attribute]) {
    w.half(list.len() as u16).half(0);
    for a in list {
        w.half(a.value).half(a.vmid);
    }
}
impl Parcel<'_> {
    /// Whether the lists fit their counters, and who gives needs a
    /// receiver and a range.
    pub fn valid(&self, how: Transfer) -> bool {
        let all = READ | WRITE | EXECUTE;
        !self.access.is_empty()
            && !self.ranges.is_empty()
            && u16::try_from(self.access.len()).is_ok()
            && u16::try_from(self.attributes.len()).is_ok()
            && self.access.iter().all(|a| a.rights & !all == 0)
            && (how != Transfer::Donate || self.access.len() == 1 && self.access[0].rights == all)
    }
    /// The request that gives the first [`MAX_RANGES`] ranges away. When
    /// there are more, [`append`] has to follow. `clear` wipes the memory.
    pub fn give(&self, w: &mut Writer<'_>, clear: bool) {
        let more = self.ranges.len() > MAX_RANGES;
        let flags = u8::from(clear) | u8::from(more) << 1;
        w.bytes(&[u8::from(self.io), 0, flags, 0]).word(self.label);
        self.lists(w);
    }
    /// The request for the handle of memory that was given away through the
    /// secure world.
    pub fn lookup(&self, w: &mut Writer<'_>) {
        w.word(u32::from(self.io)).word(self.label);
        self.lists(w);
    }
    fn lists(&self, w: &mut Writer<'_>) {
        access(w, self.access);
        ranges(w, &self.ranges[..self.ranges.len().min(MAX_RANGES)], 0);
        attributes(w, self.attributes);
    }
}
/// More ranges for a parcel, up to [`MAX_RANGES`]. `last` ends it.
pub fn append(w: &mut Writer<'_>, handle: u32, list: &[Range], last: bool) {
    w.word(handle).word(u32::from(last));
    ranges(w, &list[..list.len().min(MAX_RANGES)], 0);
}
/// How to accept a parcel. linux: `gh_rm_mem_accept()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Accept<'a> {
    /// Handle from [`crate::event::Event::MemShared`].
    pub handle: u32,
    /// Device registers and not DRAM.
    pub io: bool,
    /// How it was given.
    pub transfer: Transfer,
    /// Check the label.
    pub label: Option<u32>,
    /// Check who has access. Empty checks nothing.
    pub access: &'a [Access],
    /// Check the attributes.
    pub attributes: &'a [Attribute],
    /// Where to map it. Empty lets the resource manager choose.
    pub ranges: &'a [Range],
    /// Map it in one piece.
    pub contiguous: bool,
    /// Wipe it when it is released.
    pub wipe: bool,
    /// The machine to map it for, zero for this one.
    pub map_for: Vmid,
}
impl Accept<'_> {
    /// Whether the resource manager may answer in several replies.
    pub const fn piecemeal(&self) -> bool {
        self.ranges.is_empty() && !self.contiguous
    }
    /// The request. `done` ends a series of them.
    pub fn write(&self, w: &mut Writer<'_>, done: bool) {
        let check = !self.access.is_empty() || !self.attributes.is_empty();
        let flags = u8::from(check) << 1
            | u8::from(self.label.is_some()) << 2
            | u8::from(self.contiguous) << 4
            | u8::from(self.wipe) << 5
            | u8::from(done) << 7;
        let (io, how) = (u8::from(self.io), self.transfer as u8);
        w.word(self.handle).bytes(&[io, how, flags, 0]);
        w.word(self.label.unwrap_or(0));
        access(w, self.access);
        ranges(
            w,
            &self.ranges[..self.ranges.len().min(MAX_RANGES)],
            self.map_for,
        );
        attributes(w, self.attributes);
    }
}
/// Ranges in a reply to [`ACCEPT`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Accepted<'a> {
    /// Another call returns more.
    pub more: bool,
    entries: &'a [[u8; 16]],
}
impl<'a> Accepted<'a> {
    /// Decode a reply. `None` if its length does not match its count.
    pub fn parse(reply: &'a [u8]) -> Option<Self> {
        let (head, rest) = reply.split_first_chunk::<4>()?;
        let (entries, tail) = rest.as_chunks::<16>();
        let n = usize::from(u16::from_le_bytes([head[0], head[1]]));
        (tail.is_empty() && entries.len() == n).then_some(Self {
            more: head[2] & 1 != 0,
            entries,
        })
    }
    /// The ranges, as they are in this machine.
    pub fn ranges(&self) -> impl Iterator<Item = Range> + use<'a> {
        self.entries.iter().map(|e| {
            let (base, size) = e.split_at(8);
            Range {
                base: long(base, 0).unwrap_or(0),
                size: long(size, 0).unwrap_or(0),
            }
        })
    }
}
/// The request of [`RELEASE`] and [`RECLAIM`].
pub fn end(w: &mut Writer<'_>, handle: u32, clear: bool) {
    w.word(handle).word(u32::from(clear));
}
/// Who hears about a parcel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tell<'a> {
    /// Tell these machines that they can accept it.
    Shared(&'a [Vmid]),
    /// Tell the owner that it is released.
    Released,
    /// Tell the owner that it is accepted.
    Accepted,
}
/// The request of [`NOTIFY`]. `tag` names the service that uses the memory.
pub fn notify(w: &mut Writer<'_>, handle: u32, tell: Tell<'_>, tag: u32) {
    let flags = match tell {
        Tell::Shared(_) => 1,
        Tell::Released => 2,
        Tell::Accepted => 4,
    };
    w.word(handle).word(flags).word(tag);
    if let Tell::Shared(to) = tell {
        w.half(to.len() as u16).half(0);
        for vmid in to {
            w.half(*vmid).half(0);
        }
    }
}
/// Decode a reply that is a handle.
pub fn handle(reply: &[u8]) -> Option<u32> {
    if reply.len() == 4 {
        word(reply, 0)
    } else {
        None
    }
}
/// The lists after the header of an event: access, sizes and attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lists<'a> {
    access: &'a [[u8; 4]],
    sizes: &'a [[u8; 8]],
    attributes: &'a [[u8; 4]],
}
impl<'a> Lists<'a> {
    pub(crate) fn parse(b: &'a [u8]) -> Option<Self> {
        let n = usize::try_from(word(b, 0)?).ok()?;
        let end = n.checked_mul(4)?.checked_add(4)?;
        let access = b.get(4..end)?.as_chunks().0;
        let b = &b[end..];
        let end = 4 + usize::from(half(b, 0)?) * 8;
        let sizes = b.get(4..end)?.as_chunks().0;
        let b = &b[end..];
        let end = 4 + usize::from(half(b, 0)?) * 4;
        let attributes = b.get(4..end)?.as_chunks().0;
        (b.len() == end).then_some(Self {
            access,
            sizes,
            attributes,
        })
    }
    /// Who has access.
    pub fn access(&self) -> impl Iterator<Item = Access> + use<'a> {
        self.access.iter().map(|e| Access {
            vmid: u16::from_le_bytes([e[0], e[1]]),
            rights: e[2],
        })
    }
    /// Bytes of each range.
    pub fn sizes(&self) -> impl Iterator<Item = u64> + use<'a> {
        self.sizes.iter().map(|e| u64::from_le_bytes(*e))
    }
    /// Attributes.
    pub fn attributes(&self) -> impl Iterator<Item = Attribute> + use<'a> {
        self.attributes.iter().map(|e| Attribute {
            value: u16::from_le_bytes([e[0], e[1]]),
            vmid: u16::from_le_bytes([e[2], e[3]]),
        })
    }
}
