//! FastRPC's packed argument, offset and physical-page tables.
//!
//! linux: get_args, put_args, smq_invoke_buf_start, smq_phy_page_start,
//! fastrpc_get_meta_size and fastrpc_get_args.
use crate::{Class, Error, Protocol, Result, Scalars};
use hw::{BusAddr, ByteSource};
/// DSP page size in this protocol profile.
pub const PAGE: u64 = 4096;
/// Alignment of each independent inline argument.
pub const ALIGN: usize = 128;
/// Number of returned file descriptor slots.
pub const RELEASES: usize = 16;
/// Number of shared CRC entries.
pub const CRCS: usize = 64;
/// Number of optional downstream performance fields.
pub const COUNTERS: usize = 12;
/// Peer-visible DMA address format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Space {
    /// Unmodified physical or bus address.
    Direct,
    /// Four-bit SMMU context bank tag above a 32-bit IOVA.
    Bank(u8),
    /// SMMU context bank from bit 56 up, for chips with
    /// `qcom,dsp-iova-format`. The host keeps the IOVA within the bus width
    /// of the bank (`ubs`). linux: `SID_POS_IN_IOVA`
    Wide(u8),
}

impl Space {
    /// Check an entire dedicated mapping before publishing any page.
    pub fn region(self, address: u64, size: u64) -> Result<Page> {
        match self {
            Self::Direct => Page::new(address, size),
            Self::Bank(bank) if bank < 16 => {
                let base = BusAddr(address)
                    .with_tag32(u32::from(bank), size)
                    .ok_or(Error::Address)?;
                Page::new(base.0, size)
            }
            Self::Bank(_) => Err(Error::Address),
            Self::Wide(bank) => {
                if address >= WIDE || size > WIDE - address {
                    return Err(Error::Address);
                }
                Page::new(u64::from(bank) << 56 | address, size)
            }
        }
    }
    /// Remove the context bank only if the entire extent belongs to it.
    pub fn untag(self, page: Page) -> Result<u64> {
        match self {
            Self::Direct => Ok(page.address),
            Self::Bank(bank) if bank < 16 => BusAddr(page.address)
                .untag32(u32::from(bank), page.size)
                .map(|a| a.0)
                .ok_or(Error::Address),
            Self::Bank(_) => Err(Error::Address),
            Self::Wide(bank) => {
                let low = page.address & (WIDE - 1);
                if page.address >> 56 != u64::from(bank) || page.size > WIDE - low {
                    return Err(Error::Address);
                }
                Ok(low)
            }
        }
    }
}
/// First address that reaches into the tag of [`Space::Wide`].
const WIDE: u64 = 1 << 56;
/// A nonempty, page-aligned peer mapping. Construction checks its exclusive end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Page {
    address: u64,
    size: u64,
}
impl Page {
    /// Require complete 4 KiB pages and a representable exclusive end.
    pub const fn new(address: u64, size: u64) -> Result<Self> {
        if size == 0
            || !address.is_multiple_of(PAGE)
            || !size.is_multiple_of(PAGE)
            || address.checked_add(size).is_none()
        {
            return Err(Error::Address);
        }
        Ok(Self { address, size })
    }
    /// Start address, including any context-bank tag.
    pub const fn address(self) -> u64 {
        self.address
    }
    /// Number of bytes.
    pub const fn size(self) -> u64 {
        self.size
    }
    /// Exclusive end.
    pub const fn end(self) -> u64 {
        self.address + self.size
    }
    /// Whether two peer-visible windows overlap.
    pub const fn overlaps(self, other: Self) -> bool {
        self.address < other.end() && other.address < self.end()
    }
    /// Minimal page span for nonempty bytes within this mapping.
    pub fn span(self, offset: u64, count: u64) -> Result<Self> {
        let end = offset
            .checked_add(count)
            .filter(|end| *end <= self.size)
            .ok_or(Error::Address)?;
        if count == 0 {
            return Err(Error::Length);
        }
        let start = offset & !(PAGE - 1);
        let size = end.checked_next_multiple_of(PAGE).ok_or(Error::Address)? - start;
        Self::new(self.address + start, size)
    }
    /// Encode the page record.
    pub fn bytes(self) -> [u8; 16] {
        let mut b = [0; 16];
        b[..8].copy_from_slice(&self.address.to_le_bytes());
        b[8..].copy_from_slice(&self.size.to_le_bytes());
        b
    }
    /// Decode a nonempty page record.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() != 16 {
            return Err(Error::Length);
        }
        Self::new(bytes.u64_at(0), bytes.u64_at(8))
    }
}
/// Byte offsets for one argument.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Offsets {
    /// Remote argument union.
    pub argument: usize,
    /// Page count and index.
    pub list: usize,
    /// Page address and length.
    pub page: usize,
}

/// Location of the shared tables. Constructed from host-trusted call shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    protocol: Protocol,
    scalars: Scalars,
}
impl Layout {
    /// Compute table sizes for one call.
    pub const fn new(protocol: Protocol, scalars: Scalars) -> Self {
        Self { protocol, scalars }
    }
    /// Call shape.
    pub const fn scalars(self) -> Scalars {
        self.scalars
    }
    /// Locate one record triplet within metadata.
    pub const fn offsets(self, index: usize) -> Option<Offsets> {
        let count = self.scalars.count();
        if index >= count {
            return None;
        }
        Some(Offsets {
            argument: index * 16,
            list: count * 16 + index * 8,
            page: count * 24 + index * 16,
        })
    }
    /// Offset of the zero-terminated list of released DMA handles.
    pub const fn releases(self) -> usize {
        self.scalars.count() * 40
    }
    /// Offset of the 32-bit per-argument CRC list.
    pub const fn crcs(self) -> usize {
        self.releases() + RELEASES * 8
    }
    /// Offset of the remote poll marker.
    pub const fn poll(self) -> usize {
        self.crcs() + CRCS * 4
    }
    /// Offset of the unaligned downstream performance array, when present.
    pub const fn counters(self) -> Option<usize> {
        match self.protocol {
            Protocol::Downstream | Protocol::Modern => Some(self.poll() + 4),
            Protocol::Mainline => None,
        }
    }
    /// Exact metadata bytes before optional inline arguments.
    pub const fn metadata(self) -> usize {
        match self.counters() {
            Some(start) => start + COUNTERS * 8,
            None => self.poll() + 4,
        }
    }
    /// First aligned byte available for inline argument storage.
    pub const fn inline(self) -> usize {
        self.metadata().next_multiple_of(ALIGN)
    }
    /// Bytes advertised in the invocation. Downstream firmware uses the
    /// metadata extent and independent pages for each argument. Mainline
    /// includes the complete inline area in the message size.
    pub fn advertised(self, allocated: Page, used: usize) -> Result<Page> {
        if used < self.metadata() || used as u64 > allocated.size {
            return Err(Error::Length);
        }
        let len = match self.protocol {
            Protocol::Downstream | Protocol::Modern => self.metadata(),
            Protocol::Mainline => used,
        };
        allocated.span(0, len as u64)
    }
    /// Read and validate an argument. Use a private host record for all
    /// memory accesses after completion, even if validation succeeds.
    pub fn read(self, src: &(impl ByteSource + ?Sized), index: usize) -> Result<Descriptor> {
        let offsets = self.offsets(index).ok_or(Error::Argument)?;
        if src.len() < self.metadata() {
            return Err(Error::Length);
        }
        let arg = src.array_at::<16>(offsets.argument);
        let list = src.array_at::<8>(offsets.list);
        let record = src.array_at::<16>(offsets.page);
        let class = self.scalars.class(index).ok_or(Error::Argument)?;
        let argument = Argument::parse(class, arg)?;
        let page = match list.u32_at(0) {
            0 if record == [0; 16] => None,
            1 => Some(Page::parse(&record)?),
            _ => return Err(Error::Argument),
        };
        let descriptor = self.descriptor(index, argument, page)?;
        if descriptor.list() != list {
            return Err(Error::Argument);
        }
        Ok(descriptor)
    }
    /// Pair a local argument with its checked physical extent.
    pub fn descriptor(
        self,
        index: usize,
        argument: Argument,
        page: Option<Page>,
    ) -> Result<Descriptor> {
        let class = self.scalars.class(index).ok_or(Error::Argument)?;
        argument.validate(class, page)?;
        Ok(Descriptor {
            argument,
            page,
            index: index as u32,
        })
    }
}
/// One 16-byte remote argument union.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Argument {
    /// Virtual address alias and size. Only the offset within a page
    /// determines where the bytes lie in the supplied mapping.
    Buffer {
        /// Host-selected alias, never dereferenced by the host.
        alias: u64,
        /// Exact transferred byte count.
        bytes: u64,
    },
    /// DMA handle and a subrange of its mapping.
    Handle {
        /// Session-local file descriptor.
        fd: i32,
        /// First byte of the handle.
        offset: u32,
        /// Exact byte count.
        bytes: u32,
    },
}
impl Argument {
    /// Empty argument for an unused ordinary buffer.
    pub const EMPTY: Self = Self::Buffer { alias: 0, bytes: 0 };
    /// Number of bytes exposed by the argument.
    pub const fn size(self) -> u64 {
        match self {
            Self::Buffer { bytes, .. } => bytes,
            Self::Handle { bytes, .. } => bytes as u64,
        }
    }
    /// Byte offset from its page descriptor.
    pub const fn offset(self) -> u64 {
        match self {
            Self::Buffer { alias, .. } => alias & (PAGE - 1),
            Self::Handle { offset, .. } => offset as u64,
        }
    }
    /// Construct an ordinary buffer and its minimal page descriptor.
    pub fn buffer(region: Page, alias_base: u64, offset: u64, bytes: u64) -> Result<(Self, Page)> {
        if !alias_base.is_multiple_of(PAGE) {
            return Err(Error::Address);
        }
        let alias = alias_base.checked_add(offset).ok_or(Error::Address)?;
        alias.checked_add(bytes).ok_or(Error::Address)?;
        Ok((Self::Buffer { alias, bytes }, region.span(offset, bytes)?))
    }
    fn validate(self, class: Class, page: Option<Page>) -> Result<()> {
        if class.handle() != matches!(self, Self::Handle { .. }) {
            return Err(Error::Argument);
        }
        match self {
            Self::Buffer { alias, bytes } => {
                alias.checked_add(bytes).ok_or(Error::Address)?;
                if bytes == 0 && alias != 0 {
                    return Err(Error::Argument);
                }
            }
            Self::Handle { fd, .. } if fd < 0 => return Err(Error::Argument),
            Self::Handle { .. } => (),
        }
        match page {
            None if self.size() == 0 => Ok(()),
            Some(p) if self.size() != 0 => {
                let span = p.span(self.offset(), self.size())?;
                if !class.handle() && span != p {
                    return Err(Error::Argument);
                }
                Ok(())
            }
            _ => Err(Error::Argument),
        }
    }
    /// Encode the argument union, including reserved padding.
    pub fn bytes(self) -> [u8; 16] {
        let mut b = [0; 16];
        match self {
            Self::Buffer { alias, bytes } => {
                b[..8].copy_from_slice(&alias.to_le_bytes());
                b[8..].copy_from_slice(&bytes.to_le_bytes());
            }
            Self::Handle { fd, offset, bytes } => {
                b[..4].copy_from_slice(&fd.to_le_bytes());
                b[4..8].copy_from_slice(&offset.to_le_bytes());
                b[8..12].copy_from_slice(&bytes.to_le_bytes());
            }
        }
        b
    }
    fn parse(class: Class, b: [u8; 16]) -> Result<Self> {
        if class.handle() {
            if b.u32_at(12) != 0 {
                return Err(Error::Argument);
            }
            Ok(Self::Handle {
                fd: i32::from_le_bytes(b.array_at(0)),
                offset: b.u32_at(4),
                bytes: b.u32_at(8),
            })
        } else {
            Ok(Self::Buffer {
                alias: b.u64_at(0),
                bytes: b.u64_at(8),
            })
        }
    }
}
/// Verified metadata for one argument.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    argument: Argument,
    page: Option<Page>,
    index: u32,
}
impl Descriptor {
    /// Remote argument union.
    pub const fn argument(self) -> Argument {
        self.argument
    }
    /// Associated mapping.
    pub const fn page(self) -> Option<Page> {
        self.page
    }
    /// Page count followed by page index.
    pub fn list(self) -> [u8; 8] {
        let mut b = [0; 8];
        b[0] = u8::from(self.page.is_some());
        b[4..].copy_from_slice(&self.index.to_le_bytes());
        b
    }
    /// Page record, zero for an empty argument.
    pub fn page_bytes(self) -> [u8; 16] {
        self.page.map_or([0; 16], Page::bytes)
    }
    /// Obtain the three byte offsets within the argument tables.
    pub fn offsets(self, layout: Layout) -> Result<Offsets> {
        let index = self.index as usize;
        layout.descriptor(index, self.argument, self.page)?;
        layout.offsets(index).ok_or(Error::Argument)
    }
}
