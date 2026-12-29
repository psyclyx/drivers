//! Metadata extraction, relocation rules and physical extents.
use crate::{Error, Image, PAGE, PT_LOAD, Program, Result};

/// Placement of fixed and relocatable segments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Relocation {
    /// Relocate every load when any is marked, as in qcom_mdt_load.
    Together,
    /// Relocate only marked loads, as in pil_setup_region.
    Individual,
}

/// File payload source. Split entries are indexed by original program
/// number, including any holes before the first load.
#[derive(Clone, Copy, Debug)]
pub enum Storage<'a> {
    /// A complete image with payloads at p_offset.
    Embedded,
    /// Exact per-program buffers. Use None for empty segments.
    /// A hash entry may instead be embedded in the MDT header file.
    Split(&'a [Option<&'a [u8]>]),
}
impl<'a> Storage<'a> {
    pub(crate) fn payload(self, image: Image<'a>, p: Program, hash: bool) -> Result<&'a [u8]> {
        if p.file_size == 0 {
            return Ok(&[]);
        }
        let n = usize::try_from(p.file_size).map_err(|_| Error::Range(p.index))?;
        if let Self::Split(parts) = self {
            if let Some(Some(src)) = parts.get(usize::from(p.index)) {
                return if src.len() == n {
                    Ok(src)
                } else {
                    Err(Error::Part(p.index))
                };
            }
            if !hash {
                return Err(Error::Part(p.index));
            }
        }
        let start = usize::try_from(p.offset).map_err(|_| Error::Range(p.index))?;
        let end = start.checked_add(n).ok_or(Error::Range(p.index))?;
        image.bytes.get(start..end).ok_or(Error::Part(p.index))
    }
}

/// Signed MDT ranges, concatenated in this order for PAS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Metadata<'a> {
    header: &'a [u8],
    hash: &'a [u8],
}
impl<'a> Metadata<'a> {
    /// Header, program table and any included padding.
    pub const fn header(self) -> &'a [u8] {
        self.header
    }
    /// Hash table, signature and certificates.
    pub const fn hash(self) -> &'a [u8] {
        self.hash
    }
    /// Required contiguous metadata storage.
    pub const fn size(self) -> usize {
        self.header.len() + self.hash.len()
    }
    /// Join the ranges. On a short buffer, no byte changes.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let out = dst.get_mut(..self.size()).ok_or(Error::Storage)?;
        let (a, b) = out.split_at_mut(self.header.len());
        a.copy_from_slice(self.header);
        b.copy_from_slice(self.hash);
        Ok(self.size())
    }
}
impl<'a> Image<'a> {
    /// Borrow the secure monitor metadata, including the packed MDT case
    /// where the hash follows the header irrespective of its ELF offset.
    /// The flags alone tell the hash record, whatever its type is.
    /// linux: qcom_mdt_read_metadata in 6.12
    pub fn metadata(self, storage: Storage<'a>) -> Result<Metadata<'a>> {
        let mut programs = self.programs();
        let prefix = programs.next().ok_or(Error::Metadata)?;
        let n = usize::try_from(prefix.file_size).map_err(|_| Error::Metadata)?;
        if prefix.kind == PT_LOAD || prefix.hash() || prefix.offset != 0 || n < self.table_end {
            return Err(Error::Metadata);
        }
        let header = self.bytes.get(..n).ok_or(Error::Metadata)?;
        let mut candidates = programs.filter(|p| p.hash());
        let hash = candidates.next().ok_or(Error::Metadata)?;
        if candidates.next().is_some() || hash.file_size == 0 {
            return Err(Error::Metadata);
        }
        let size = n
            .checked_add(usize::try_from(hash.file_size).map_err(|_| Error::Overflow)?)
            .ok_or(Error::Overflow)?;
        let external = matches!(storage,Storage::Split(parts) if matches!(parts.get(usize::from(hash.index)),Some(Some(_))));
        let bytes = if !external && size == self.bytes.len() {
            &self.bytes[n..]
        } else {
            if !external && hash.offset < prefix.file_size {
                return Err(Error::Metadata);
            }
            storage.payload(self, hash, true)?
        };
        Ok(Metadata {
            header,
            hash: bytes,
        })
    }
    /// Measure the primary physical load region. For individual relocation
    /// with mixed programs the fixed segments are placed separately.
    pub fn layout(self, rule: Relocation) -> Result<Layout<'a>> {
        let relocatable = self.loads().any(Program::relocatable);
        let mut low = u64::MAX;
        let mut high = 0;
        let mut alignment = 1;
        let mut count = 0;
        for p in self.loads() {
            if p.size < p.file_size || (p.alignment != 0 && !p.alignment.is_power_of_two()) {
                return Err(Error::Segment(p.index));
            }
            let end = p.address.checked_add(p.size).ok_or(Error::Range(p.index))?;
            p.offset
                .checked_add(p.file_size)
                .ok_or(Error::Range(p.index))?;
            count += 1;
            if !relocatable || rule == Relocation::Together || p.relocatable() {
                if p.address < low {
                    low = p.address;
                    alignment = p.alignment.max(1);
                }
                high = high.max(end);
            }
        }
        if count == 0 {
            return Err(Error::Empty);
        }
        let end = align(high, PAGE).ok_or(Error::Overflow)?;
        Ok(Layout {
            image: self,
            rule,
            low,
            size: end - low,
            alignment,
            relocatable,
            count,
        })
    }
}

pub(crate) fn align(n: u64, alignment: u64) -> Option<u64> {
    n.checked_add(alignment - 1).map(|v| v & !(alignment - 1))
}
/// Validated extent and segment count, before selecting memory.
#[derive(Clone, Copy, Debug)]
pub struct Layout<'a> {
    image: Image<'a>,
    rule: Relocation,
    low: u64,
    size: u64,
    alignment: u64,
    relocatable: bool,
    count: usize,
}
impl<'a> Layout<'a> {
    /// Number of destination records needed in [`Self::place`].
    pub const fn count(self) -> usize {
        self.count
    }
    /// Lowest link-time physical address in the primary region.
    pub const fn origin(self) -> u64 {
        self.low
    }
    /// Link-time alignment of the lowest primary segment.
    pub const fn alignment(self) -> u64 {
        self.alignment
    }
    /// Region end rounded to the MDT page minus [`Self::origin`].
    pub const fn size(self) -> u64 {
        self.size
    }
    /// PIL allocation size, rounded according to the first segment alignment.
    pub fn allocation(self) -> Result<u64> {
        let granularity = if self.alignment >= 1 << 22 {
            1 << 22
        } else if self.alignment >= 1 << 20 {
            1 << 20
        } else {
            PAGE
        };
        align(self.size, granularity).ok_or(Error::Overflow)
    }
    /// Whether [`Self::place`] requires a relocation address.
    pub const fn relocatable(self) -> bool {
        self.relocatable
    }
    /// Resolve payloads and physical destinations. Supply a relocation
    /// address only for relocatable images. Uses caller-owned sort space.
    /// On failure discard the contents of the scratch array.
    pub fn place<'b>(
        self,
        storage: Storage<'a>,
        relocate: Option<u64>,
        scratch: &'b mut [Segment<'a>],
    ) -> Result<Plan<'a, 'b>> {
        let base = match (relocate, self.relocatable) {
            (None, false) => self.low,
            (Some(base), true) if base % PAGE == self.low % PAGE => base,
            _ => return Err(Error::Relocation),
        };
        base.checked_add(self.size).ok_or(Error::Overflow)?;
        let segments = scratch.get_mut(..self.count).ok_or(Error::Storage)?;
        let mut entry = None;
        for (slot, p) in segments.iter_mut().zip(self.image.loads()) {
            let primary = !self.relocatable || self.rule == Relocation::Together || p.relocatable();
            let address = if primary {
                base.checked_add(p.address - self.low)
                    .ok_or(Error::Range(p.index))?
            } else {
                p.address
            };
            let size = usize::try_from(p.size).map_err(|_| Error::Range(p.index))?;
            let bytes = storage.payload(self.image, p, false)?;
            *slot = Segment {
                index: p.index,
                address,
                size,
                bytes,
                primary,
            };
            let ip = self.image.header().entry;
            if primary && p.address <= ip && ip < p.address + p.size {
                entry = Some(address + (ip - p.address));
            }
        }
        segments.sort_unstable_by_key(|s| s.address);
        for pair in segments.windows(2) {
            if pair[0].end() > pair[1].address {
                return Err(Error::Overlap(pair[1].index));
            }
        }
        Ok(Plan {
            layout: self,
            storage,
            base,
            segments,
            entry,
        })
    }
}
/// Physical load descriptor. Validated descriptors are borrowed from a
/// [`Plan`]. The trailing bytes from payload end to memory size are zero fill.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Segment<'a> {
    index: u16,
    address: u64,
    size: usize,
    bytes: &'a [u8],
    primary: bool,
}
impl<'a> Segment<'a> {
    /// Empty sorting slot.
    pub const EMPTY: Self = Self {
        index: 0,
        address: 0,
        size: 0,
        bytes: &[],
        primary: false,
    };
    /// Program and split payload index.
    pub const fn index(self) -> u16 {
        self.index
    }
    /// First destination byte.
    pub const fn address(self) -> u64 {
        self.address
    }
    /// Exclusive physical end.
    pub const fn end(self) -> u64 {
        self.address + self.size as u64
    }
    /// In-memory size.
    pub const fn size(self) -> usize {
        self.size
    }
    /// Initialized bytes.
    pub const fn bytes(self) -> &'a [u8] {
        self.bytes
    }
    /// Number of BSS or padding bytes to zero.
    pub const fn zeros(self) -> usize {
        self.size - self.bytes.len()
    }
    /// Offset in a physical memory window, only if the complete load
    /// fits and the window's exclusive end is representable.
    pub fn offset(self, base: u64, len: usize) -> Option<usize> {
        let end = base.checked_add(len as u64)?;
        if self.size == 0 || self.end() > end {
            return None;
        }
        usize::try_from(self.address.checked_sub(base)?).ok()
    }
    /// Member of the PAS memory setup region.
    pub const fn primary(self) -> bool {
        self.primary
    }
}
/// Immutable, fully resolved load plan.
#[derive(Clone, Copy, Debug)]
pub struct Plan<'a, 'b> {
    layout: Layout<'a>,
    storage: Storage<'a>,
    base: u64,
    segments: &'b [Segment<'a>],
    entry: Option<u64>,
}
impl<'a, 'b> Plan<'a, 'b> {
    /// Original measured extent.
    pub const fn layout(self) -> Layout<'a> {
        self.layout
    }
    /// Start of the primary region.
    pub const fn base(self) -> u64 {
        self.base
    }
    /// Physical entry point within the primary segments, when present.
    pub const fn entry(self) -> Option<u64> {
        self.entry
    }
    /// Verified destinations in ascending order.
    pub const fn segments(self) -> &'b [Segment<'a>] {
        self.segments
    }
    /// Signed firmware ranges for authentication and reset.
    pub fn metadata(self) -> Result<Metadata<'a>> {
        self.layout.image.metadata(self.storage)
    }
}
