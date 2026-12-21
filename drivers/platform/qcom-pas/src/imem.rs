//! PIL relocation records in IMEM.
//!
//! The boot owner supplies a dedicated mapping of the PIL table. The
//! controller can publish only a validated primary image via
//! [`Controller::publish_record`](crate::Controller::publish_record).
//! Attach one table to all processors that share this physical window.

use crate::{Error, Fault, Invalid, Result, error::STATE};
use hw::{Barrier, Fence, Mmio};
use scm::memory::Region;

hw::regs! {
    /// PIL relocation information window.
    pub map IMEM {
        /// Name, low and high address words, then length.
        ENTRY: u32 = 0x00, region, unordered;
    }
}

/// Packed size of a pil_image_info record.
pub const BYTES: usize = 20;
/// Linux PIL_NUM_DESC.
pub const MAX: usize = 16;
const BAD: Error = Error::Invalid(Invalid::Record);
const EMPTY: Region = Region { base: 0, size: 0 };

/// Exact eight-byte identifier with zero padding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Name([u8; 8]);
impl Name {
    /// Supply one through eight printable ASCII characters. For consumers
    /// expecting C strings supply at most seven. No truncation is applied.
    pub fn new(text: &[u8]) -> Result<Self> {
        if text.is_empty() || text.len() > 8 || !text.iter().all(u8::is_ascii_graphic) {
            return Err(BAD);
        }
        let mut name = [0; 8];
        name[..text.len()].copy_from_slice(text);
        Ok(Self(name))
    }
    /// Stored name, including padding.
    pub const fn bytes(self) -> [u8; 8] {
        self.0
    }
}
/// Slot retained by a PAS controller, including a partially written record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record {
    name: Name,
    slot: u8,
    published: bool,
}
impl Record {
    /// Record index in the supplied table.
    pub const fn index(self) -> usize {
        self.slot as usize
    }
    /// Pinned identifier.
    pub const fn name(self) -> Name {
        self.name
    }
    /// All fields committed and verified. A partial record requires
    /// [`Controller::clear_record`](crate::Controller::clear_record) before boot.
    pub const fn published(self) -> bool {
        self.published
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
struct Entry {
    name: Name,
    region: Region,
}
impl Entry {
    fn words(self) -> [u32; 5] {
        let name = u64::from_le_bytes(self.name.bytes());
        [
            name as u32,
            (name >> 32) as u32,
            self.region.base as u32,
            (self.region.base >> 32) as u32,
            self.region.size as u32,
        ]
    }
}
fn check(region: Region) -> Result<()> {
    if region.end().is_none()
        || region.size >= u64::from(u32::MAX)
        || region.base as u32 == u32::MAX
        || (region.base >> 32) as u32 == u32::MAX
    {
        return Err(BAD);
    }
    Ok(())
}

/// Sole writer of the firmware-owned PIL information window. Keep the
/// table and all allocations pinned while records are held by controllers.
#[must_use]
pub struct Table<M> {
    io: M,
    entries: [Option<Entry>; MAX],
    count: usize,
    ready: bool,
}
impl<M: Mmio> Table<M> {
    /// Validate a dedicated, word-aligned IMEM aperture without I/O.
    pub fn new(io: M, span: usize) -> Result<Self> {
        if !span.is_multiple_of(BYTES) || !(1..=MAX).contains(&(span / BYTES)) {
            return Err(BAD);
        }
        Ok(Self {
            io,
            entries: [None; MAX],
            count: span / BYTES,
            ready: false,
        })
    }
    /// Number of physical slots.
    pub const fn capacity(&self) -> usize {
        self.count
    }
    /// Size is zero for a name retained across restarts.
    pub fn lookup(&self, name: Name) -> Option<Region> {
        self.entries
            .iter()
            .flatten()
            .find(|e| e.name == name)
            .map(|e| e.region)
    }
    fn write(&self, index: usize, word: usize, v: u32) -> Result<()> {
        // The base in every other packed entry is only four-byte aligned.
        let r = ENTRY.at(index, BYTES).at(word, 4);
        self.io.write(r, v);
        match self.io.read(r) {
            u32::MAX => Err(Error::Gone),
            actual if actual == v => Ok(()),
            _ => Err(Error::Device(Fault::Record)),
        }
    }
    /// Cold initialization, with all processors stopped. Repeating after
    /// an interrupted clear is safe. A running table cannot be reset.
    pub fn start(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.ready {
            return Err(STATE);
        }
        for i in 0..self.count {
            for word in (0..5).rev() {
                self.write(i, word, 0)?;
            }
        }
        h.fence(Fence::Full);
        self.ready = true;
        Ok(())
    }
    pub(crate) fn reserve(&mut self, name: Name, region: Region) -> Result<Record> {
        if !self.ready {
            return Err(STATE);
        }
        check(region)?;
        let entries = &mut self.entries[..self.count];
        let i = entries
            .iter()
            .position(|entry| entry.is_none_or(|e| e.name == name))
            .ok_or(BAD)?;
        if entries[i].is_some_and(|e| e.region.size != 0) {
            return Err(STATE);
        }
        entries[i] = Some(Entry { name, region });
        Ok(Record {
            slot: i as u8,
            name,
            published: false,
        })
    }
    pub(crate) fn publish(&self, h: &(impl Barrier + ?Sized), r: &mut Record) -> Result<()> {
        let i = r.index();
        let words = self.entries[i].ok_or(STATE)?.words();
        for (w, &value) in words[..4].iter().enumerate() {
            self.write(i, w, value)?;
        }
        h.fence(Fence::Full);
        self.write(i, 4, words[4])?;
        r.published = true;
        Ok(())
    }
    pub(crate) fn clear(
        &mut self,
        h: &(impl Barrier + ?Sized),
        r: &mut Record,
        region: Region,
    ) -> Result<()> {
        let i = r.index();
        if self.entries[i]
            != Some(Entry {
                name: r.name,
                region,
            })
        {
            return Err(STATE);
        }
        let entry = Entry {
            name: r.name,
            region: EMPTY,
        };
        r.published = false;
        self.write(i, 4, 0)?;
        h.fence(Fence::Full);
        // Restore the canonical name even after an interrupted first write.
        for (w, &value) in entry.words()[..4].iter().enumerate() {
            self.write(i, w, value)?;
        }
        self.entries[i] = Some(entry);
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    #[kani::unwind(10)]
    fn packed_little_endian_fields() {
        let region = Region {
            base: kani::any(),
            size: kani::any(),
        };
        let text: [u8; 8] = kani::any();
        let Ok(name) = Name::new(&text) else {
            return;
        };
        if check(region).is_ok() {
            let [a, b, c, d, e] = Entry { name, region }.words();
            assert_eq!([a.to_le_bytes(), b.to_le_bytes()].as_flattened(), text);
            assert_eq!(u64::from(c) | (u64::from(d) << 32), region.base);
            assert_eq!(u64::from(e), region.size);
            assert!(region.size > 0 && region.end().is_some());
            assert!([a, b, c, d, e].iter().all(|word| *word != u32::MAX));
        }
    }
    #[kani::proof]
    #[kani::unwind(10)]
    fn unambiguous_names() {
        let text: [u8; 10] = kani::any();
        let n: usize = kani::any();
        kani::assume(n <= 10);
        if let Ok(name) = Name::new(&text[..n]) {
            assert!(n > 0 && n <= 8);
            let bytes = name.bytes();
            for (i, &v) in bytes.iter().enumerate() {
                if i < n {
                    assert!(v == text[i] && v != 0);
                } else {
                    assert_eq!(v, 0);
                }
            }
        }
    }
}
