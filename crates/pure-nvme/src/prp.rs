//! Data pointer construction: PRP lists and SGLs (NVMe base spec §4.1
//! "Physical Region Page Entry and List", §4.4 "Scatter Gather List";
//! Linux `nvme_pci_setup_data_prp()`, `nvme_pci_setup_data_sgl()`,
//! `nvme_pci_setup_data_simple()`, `nvme_pci_use_sgls()`).
//!
//! The driver never sees payload memory. The caller describes a transfer as
//! a sequence of bus-address [`Segment`]s and provides a `DmaBuffer` for the
//! list the controller will read; [`PrpBuilder`] and [`build_sgl`] fill the
//! list and return the two PRP entries or the one SGL descriptor that go in
//! the SQE.
//!
//! ## PRP rules (§4.1.1, §4.1.2)
//!
//! * PRP1 is the start of the transfer and is the only entry that may have
//!   a non-zero offset within its page.
//! * If the transfer fits in PRP1's page, PRP2 is reserved (0).
//! * If it needs exactly one more page, PRP2 is that page's address.
//! * Otherwise PRP2 points at a PRP list: page-aligned entries, one per
//!   page of the remaining transfer. When a list page fills and more
//!   entries remain, its last slot holds the address of the next list page
//!   instead of a data page (Linux moves the displaced entry into the new
//!   page: `prp_list[0] = old_prp_list[i - 1]; old_prp_list[i - 1] = chain`).
//! * Every segment boundary other than the start and end of the transfer
//!   must fall on a page boundary; a caller with a gap mid-page must use
//!   SGLs (Linux: `req_phys_gap_mask(req) & (NVME_CTRL_PAGE_SIZE - 1)`
//!   forces SGL).
//!
//! ## SGL rules (§4.4)
//!
//! One segment: a Data Block descriptor inline in the SQE. Several: Data
//! Block descriptors in the list and a Last Segment descriptor in the SQE.
//! Linux never emits chained SGL segments and neither do we.

use pure_hw::{BusAddr, DmaBuffer};

use crate::error::Invalid;
use crate::wire::sgl::SglDescriptor;
use crate::wire::sqe::Sqe;

/// Size of one PRP entry.
pub const PRP_ENTRY_SIZE: usize = 8;

/// Linux's default `sgl_threshold` module parameter (`SZ_32K`): use SGLs
/// when the average segment is at least this large.
pub const SGL_THRESHOLD_DEFAULT: u32 = 32 * 1024;

/// A physically contiguous piece of a transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Segment {
    /// Bus address of the first byte.
    pub addr: BusAddr,
    /// Length in bytes.
    pub len: usize,
}

impl Segment {
    /// A segment.
    #[must_use]
    pub const fn new(addr: BusAddr, len: usize) -> Self {
        Self { addr, len }
    }
    /// Bus address one past the last byte.
    #[must_use]
    pub const fn end(&self) -> u64 {
        self.addr.0 + self.len as u64
    }
}

/// Why a data pointer could not be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrpError {
    /// The transfer has no bytes.
    Empty,
    /// No list buffer was supplied but the transfer needs one.
    ListRequired,
    /// The list buffer cannot hold the entries needed.
    ListTooSmall {
        /// Bytes the list needs.
        need: usize,
        /// Bytes the buffer has.
        have: usize,
    },
    /// The list buffer's bus address is not 8-byte aligned (PRP) or
    /// 16-byte aligned (SGL).
    ListMisaligned,
    /// Segment `index` does not start on a page boundary, or the segment
    /// before it does not end on one. Use SGLs for this transfer.
    SegmentNotPageAligned {
        /// Index of the offending segment.
        index: usize,
    },
    /// A segment has zero length.
    EmptySegment {
        /// Index of the offending segment.
        index: usize,
    },
    /// Page shift outside 12..=27 (`CC.MPS` is 4 bits above 4 KiB).
    PageShift(u8),
}

/// The controller's memory page size (`CC.MPS`), the unit of PRP entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PageSize {
    shift: u8,
}

impl PageSize {
    /// Page shift 12 (4 KiB), the only size Linux uses (`NVME_CTRL_PAGE_SHIFT`).
    pub const SHIFT_4K: Self = Self { shift: 12 };

    /// From a shift in 12..=27.
    pub const fn from_shift(shift: u8) -> Result<Self, PrpError> {
        if shift < 12 || shift > 27 {
            return Err(PrpError::PageShift(shift));
        }
        Ok(Self { shift })
    }
    /// The shift.
    #[inline(always)]
    #[must_use]
    pub const fn shift(self) -> u8 {
        self.shift
    }
    /// The page size in bytes.
    #[inline(always)]
    #[must_use]
    pub const fn bytes(self) -> u64 {
        1u64 << self.shift
    }
    /// Mask of the offset bits.
    #[inline(always)]
    #[must_use]
    pub const fn mask(self) -> u64 {
        self.bytes() - 1
    }
    /// `CC.MPS` encoding (`shift - 12`).
    #[inline(always)]
    #[must_use]
    pub const fn mps(self) -> u32 {
        (self.shift - 12) as u32
    }
    /// Offset of `addr` within its page.
    #[inline(always)]
    #[must_use]
    pub const fn offset_of(self, addr: u64) -> u64 {
        addr & self.mask()
    }
    /// PRP entries per list page (Linux `NVME_CTRL_PAGE_SIZE >> 3`).
    #[inline(always)]
    #[must_use]
    pub const fn entries_per_list_page(self) -> usize {
        (self.bytes() as usize) / PRP_ENTRY_SIZE
    }
    /// Number of PRP entries a transfer of `len` bytes starting at `addr`
    /// occupies: one for the (possibly partial) first page, then one per
    /// page.
    #[must_use]
    pub const fn prp_entries(self, addr: u64, len: u64) -> u64 {
        if len == 0 {
            return 0;
        }
        let first = self.bytes() - self.offset_of(addr);
        if len <= first {
            1
        } else {
            1 + (len - first).div_ceil(self.bytes())
        }
    }
}

/// The two PRP entries of an SQE plus how much of the list was written.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Prps {
    /// PRP Entry 1.
    pub prp1: u64,
    /// PRP Entry 2: 0, a page address, or the list address.
    pub prp2: u64,
    /// Bytes of the list buffer in use (0 when PRP2 is not a list).
    pub list_bytes: usize,
}

impl Prps {
    /// Install into a command.
    #[inline]
    #[must_use]
    pub const fn apply(self, sqe: Sqe) -> Sqe {
        sqe.with_prps(self.prp1, self.prp2)
    }
    /// Does PRP2 point at a list?
    #[inline]
    #[must_use]
    pub const fn uses_list(&self) -> bool {
        self.list_bytes != 0
    }
}

/// Memory a PRP list or SGL segment may be written into: a `&mut D`, an
/// `Option<&mut D>`, or [`NoList`] when the caller knows the transfer fits
/// in the SQE's own data pointer (at most two pages for PRPs, one segment
/// for SGLs).
pub trait ListMemory {
    /// The buffer type.
    type Buf: DmaBuffer;
    /// The buffer, if there is one.
    fn buffer(&mut self) -> Option<&mut Self::Buf>;
}

impl<D: DmaBuffer> ListMemory for &mut D {
    type Buf = D;
    #[inline]
    fn buffer(&mut self) -> Option<&mut D> {
        Some(self)
    }
}

impl<D: DmaBuffer> ListMemory for Option<&mut D> {
    type Buf = D;
    #[inline]
    fn buffer(&mut self) -> Option<&mut D> {
        self.as_deref_mut()
    }
}

/// "No list memory": the transfer must fit without one, or building fails
/// with [`PrpError::ListRequired`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NoList;

impl DmaBuffer for NoList {
    fn bus_addr(&self) -> BusAddr {
        BusAddr(0)
    }
    fn len(&self) -> usize {
        0
    }
    fn read_bytes(&self, _: usize, _: &mut [u8]) {}
    fn write_bytes(&mut self, _: usize, _: &[u8]) {}
}

impl ListMemory for NoList {
    type Buf = NoList;
    #[inline]
    fn buffer(&mut self) -> Option<&mut NoList> {
        None
    }
}

/// Incremental PRP construction over caller-supplied list memory.
///
/// Feed segments in transfer order with [`push`](Self::push), then
/// [`finish`](Self::finish). The list is only touched once a third entry
/// is needed, so small transfers never require one (`list` may be [`NoList`]).
pub struct PrpBuilder<L> {
    list: L,
    page: PageSize,
    list_base: u64,
    list_len: usize,
    prp1: u64,
    second: u64,
    count: u64,
    write_idx: usize,
    prev_end: u64,
    segments: usize,
}

impl<L: ListMemory> PrpBuilder<L> {
    /// Start building with page size `page` over `list`.
    pub fn new(page: PageSize, mut list: L) -> Result<Self, PrpError> {
        let (list_base, list_len) = match list.buffer() {
            Some(l) => (l.bus_addr().0, l.len()),
            None => (0, 0),
        };
        if list_base % PRP_ENTRY_SIZE as u64 != 0 {
            return Err(PrpError::ListMisaligned);
        }
        Ok(Self {
            list,
            page,
            list_base,
            list_len,
            prp1: 0,
            second: 0,
            count: 0,
            write_idx: 0,
            prev_end: 0,
            segments: 0,
        })
    }

    /// Append the next segment of the transfer.
    pub fn push(&mut self, seg: Segment) -> Result<(), PrpError> {
        let index = self.segments;
        if seg.len == 0 {
            return Err(PrpError::EmptySegment { index });
        }
        let mut addr = seg.addr.0;
        let mut remaining = seg.len as u64;
        if self.count == 0 {
            let first = self.page.bytes() - self.page.offset_of(addr);
            let chunk = remaining.min(first);
            self.entry(addr)?;
            addr += chunk;
            remaining -= chunk;
        } else if self.page.offset_of(addr) != 0 || self.page.offset_of(self.prev_end) != 0 {
            return Err(PrpError::SegmentNotPageAligned { index });
        }
        while remaining > 0 {
            self.entry(addr)?;
            let chunk = remaining.min(self.page.bytes());
            addr += chunk;
            remaining -= chunk;
        }
        self.prev_end = seg.end();
        self.segments += 1;
        Ok(())
    }

    /// Finish: the PRP pair for the SQE.
    pub fn finish(self) -> Result<Prps, PrpError> {
        match self.count {
            0 => Err(PrpError::Empty),
            1 => Ok(Prps {
                prp1: self.prp1,
                prp2: 0,
                list_bytes: 0,
            }),
            2 => Ok(Prps {
                prp1: self.prp1,
                prp2: self.second,
                list_bytes: 0,
            }),
            _ => Ok(Prps {
                prp1: self.prp1,
                prp2: self.list_base,
                list_bytes: self.write_idx * PRP_ENTRY_SIZE,
            }),
        }
    }

    fn entry(&mut self, addr: u64) -> Result<(), PrpError> {
        match self.count {
            0 => self.prp1 = addr,
            1 => self.second = addr,
            2 => {
                let second = self.second;
                self.write(second)?;
                self.write(addr)?;
            }
            _ => self.write(addr)?,
        }
        self.count += 1;
        Ok(())
    }

    /// Write a data page address into the next list slot, converting the
    /// previous slot into a chain pointer if it was the last in its page.
    fn write(&mut self, addr: u64) -> Result<(), PrpError> {
        let (page, base, have) = (self.page, self.list_base, self.list_len);
        let reserve = |slots: usize| {
            let need = slots * PRP_ENTRY_SIZE;
            if need > have {
                Err(PrpError::ListTooSmall { need, have })
            } else {
                Ok(())
            }
        };
        let last_in_page = |idx: usize| {
            page.offset_of(base + (idx * PRP_ENTRY_SIZE) as u64)
                == page.bytes() - PRP_ENTRY_SIZE as u64
        };
        let Some(list) = self.list.buffer() else {
            return Err(PrpError::ListRequired);
        };
        let mut slot = self.write_idx;
        reserve(slot + 1)?;
        if slot > 0 && last_in_page(slot - 1) {
            // Slot `slot` is the first of a new list page. Move the entry
            // that sits in the chain position down, and chain to this page.
            reserve(slot + 2)?;
            let displaced = list.read_u64_le((slot - 1) * PRP_ENTRY_SIZE);
            let next_page = base + (slot * PRP_ENTRY_SIZE) as u64;
            list.write_u64_le((slot - 1) * PRP_ENTRY_SIZE, next_page);
            list.write_u64_le(slot * PRP_ENTRY_SIZE, displaced);
            slot += 1;
        }
        list.write_u64_le(slot * PRP_ENTRY_SIZE, addr);
        self.write_idx = slot + 1;
        Ok(())
    }
}

/// Build PRPs for a transfer described by `segments`. `list` is `&mut buf`,
/// `Some(&mut buf)` or [`NoList`].
pub fn build_prps<L: ListMemory>(
    page: PageSize,
    segments: impl IntoIterator<Item = Segment>,
    list: L,
) -> Result<Prps, PrpError> {
    let mut b = PrpBuilder::new(page, list)?;
    for s in segments {
        b.push(s)?;
    }
    b.finish()
}

/// Build PRPs for one physically contiguous transfer. The common case for
/// identify buffers and for callers with an IOMMU presenting a flat range.
pub fn build_contiguous_prps<L: ListMemory>(
    page: PageSize,
    addr: BusAddr,
    len: usize,
    list: L,
) -> Result<Prps, PrpError> {
    build_prps(page, core::iter::once(Segment::new(addr, len)), list)
}

/// PRPs for a transfer that is known to fit in two pages (no list), such as
/// a 4 KiB identify buffer with any offset. Errors with
/// [`PrpError::ListRequired`] if a list would be needed.
pub fn prps_for_small_transfer(
    page: PageSize,
    addr: BusAddr,
    len: usize,
) -> Result<Prps, PrpError> {
    build_contiguous_prps(page, addr, len, NoList)
}

impl core::fmt::Display for PrpError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            PrpError::Empty => f.write_str("transfer has no bytes"),
            PrpError::ListRequired => {
                f.write_str("transfer needs a PRP/SGL list but none was supplied")
            }
            PrpError::ListTooSmall { need, have } => {
                write!(f, "list buffer too small: need {need} bytes, have {have}")
            }
            PrpError::ListMisaligned => f.write_str("list buffer bus address is misaligned"),
            PrpError::SegmentNotPageAligned { index } => {
                write!(
                    f,
                    "segment {index} does not start/end on a page boundary; use SGLs"
                )
            }
            PrpError::EmptySegment { index } => write!(f, "segment {index} has zero length"),
            PrpError::PageShift(s) => write!(f, "page shift {s} outside 12..=27"),
        }
    }
}

impl core::error::Error for PrpError {}

/// The SGL descriptor for an SQE plus how much of the list was written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sgl {
    /// The descriptor to place in the SQE's data pointer.
    pub descriptor: SglDescriptor,
    /// Bytes of the list buffer in use.
    pub list_bytes: usize,
}

impl Sgl {
    /// Install into a command (sets PSDT to "SGL, contiguous metadata").
    #[inline]
    #[must_use]
    pub const fn apply(self, sqe: Sqe) -> Sqe {
        sqe.with_sgl(self.descriptor.to_bytes())
    }
}

/// Build an SGL for `segments`. One segment becomes an inline Data Block
/// descriptor; more become Data Block descriptors in `list` with a Last
/// Segment descriptor inline (Linux `nvme_pci_setup_data_sgl()`).
pub fn build_sgl<L: ListMemory>(
    segments: impl IntoIterator<Item = Segment>,
    mut list: L,
) -> Result<Sgl, PrpError> {
    let mut it = segments.into_iter().enumerate();
    let Some((_, first)) = it.next() else {
        return Err(PrpError::Empty);
    };
    if first.len == 0 {
        return Err(PrpError::EmptySegment { index: 0 });
    }
    let Some((_, second)) = it.next() else {
        return Ok(Sgl {
            descriptor: SglDescriptor::data_block(first.addr.0, first.len as u32),
            list_bytes: 0,
        });
    };
    let Some(list) = list.buffer() else {
        return Err(PrpError::ListRequired);
    };
    let base = list.bus_addr().0;
    if base % SglDescriptor::SIZE as u64 != 0 {
        return Err(PrpError::ListMisaligned);
    }
    let mut n = 0usize;
    let mut put = |seg: Segment, index: usize| -> Result<(), PrpError> {
        if seg.len == 0 {
            return Err(PrpError::EmptySegment { index });
        }
        let need = (n + 1) * SglDescriptor::SIZE;
        if need > list.len() {
            return Err(PrpError::ListTooSmall {
                need,
                have: list.len(),
            });
        }
        list.write_bytes(
            n * SglDescriptor::SIZE,
            &SglDescriptor::data_block(seg.addr.0, seg.len as u32).to_bytes(),
        );
        n += 1;
        Ok(())
    };
    put(first, 0)?;
    put(second, 1)?;
    for (i, s) in it {
        put(s, i)?;
    }
    Ok(Sgl {
        descriptor: SglDescriptor::last_segment(base, n as u32),
        list_bytes: n * SglDescriptor::SIZE,
    })
}

/// Which data pointer format to use for a transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferFormat {
    /// PRP entries / list.
    Prp,
    /// SGL descriptors.
    Sgl,
}

/// The shape of a transfer, as the format heuristic needs it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TransferShape {
    /// Number of segments.
    pub segments: u32,
    /// Total bytes.
    pub bytes: u64,
    /// Offset of the first byte within its page.
    pub first_offset: u64,
    /// Does every internal segment boundary fall on a page boundary? If
    /// not, PRPs cannot describe the transfer (`req_phys_gap_mask`).
    pub page_aligned_boundaries: bool,
}

/// Linux `nvme_pci_use_sgls()` + `nvme_map_data()` + `nvme_pci_setup_data_simple()`:
///
/// * admin queue, or controller without SGL support: PRP;
/// * a gap inside a page: SGL (forced);
/// * one segment that fits in two pages: PRP (the fast path);
/// * otherwise SGL if `threshold != 0` and the average segment size is at
///   least `threshold`, else PRP.
#[must_use]
pub fn choose_format(
    sgl_supported: bool,
    is_admin_queue: bool,
    shape: TransferShape,
    page: PageSize,
    sgl_threshold: u32,
) -> TransferFormat {
    if is_admin_queue || !sgl_supported {
        return TransferFormat::Prp;
    }
    if !shape.page_aligned_boundaries {
        return TransferFormat::Sgl;
    }
    if shape.segments == 1 && shape.first_offset + shape.bytes <= 2 * page.bytes() {
        return TransferFormat::Prp;
    }
    let avg = shape.bytes.div_ceil(u64::from(shape.segments.max(1)));
    if sgl_threshold != 0 && avg >= u64::from(sgl_threshold) {
        TransferFormat::Sgl
    } else {
        TransferFormat::Prp
    }
}

/// Validate a page shift from a caller against `Invalid`, for the control
/// path's configuration.
pub const fn page_size_from_shift(shift: u8) -> Result<PageSize, Invalid> {
    match PageSize::from_shift(shift) {
        Ok(p) => Ok(p),
        Err(_) => Err(Invalid::PageShift(shift)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use pure_hw::dma::HostDma;
    use std::vec;
    use std::vec::Vec;

    /// Reference decoder: walk PRP1/PRP2/list exactly as a controller would
    /// (§4.1.2) and return the sequence of (page address, byte count).
    fn walk_prps(
        page: PageSize,
        prps: Prps,
        total: u64,
        list: &[u8],
        list_base: u64,
    ) -> Vec<(u64, u64)> {
        let mut out = Vec::new();
        let mut remaining = total;
        let first = (page.bytes() - page.offset_of(prps.prp1)).min(remaining);
        out.push((prps.prp1, first));
        remaining -= first;
        if remaining == 0 {
            return out;
        }
        if remaining <= page.bytes() {
            out.push((prps.prp2, remaining));
            return out;
        }
        let rd = |a: u64| -> u64 {
            let off = (a - list_base) as usize;
            u64::from_le_bytes(list[off..off + 8].try_into().unwrap())
        };
        let mut p = prps.prp2;
        while remaining > 0 {
            let last_in_page = page.offset_of(p) == page.bytes() - 8;
            let e = rd(p);
            if last_in_page && remaining > page.bytes() {
                // chain pointer
                p = e;
                continue;
            }
            let n = remaining.min(page.bytes());
            assert_eq!(page.offset_of(e), 0, "list entry not page aligned");
            out.push((e, n));
            remaining -= n;
            p += 8;
        }
        out
    }

    fn expected_pages(page: PageSize, segs: &[Segment]) -> Vec<(u64, u64)> {
        let mut out = Vec::new();
        for s in segs {
            let mut a = s.addr.0;
            let mut rem = s.len as u64;
            while rem > 0 {
                let n = (page.bytes() - page.offset_of(a)).min(rem);
                out.push((a, n));
                a += n;
                rem -= n;
            }
        }
        // Merge: a page split only by a segment boundary is still one PRP
        // entry if the boundary is at a page edge, so no merge is needed;
        // our segments are page aligned at joins, so entries map 1:1.
        out
    }

    #[test]
    fn small_transfers_need_no_list() {
        let p = PageSize::SHIFT_4K;
        let r = prps_for_small_transfer(p, BusAddr(0x1000), 4096).unwrap();
        assert_eq!(
            r,
            Prps {
                prp1: 0x1000,
                prp2: 0,
                list_bytes: 0
            }
        );
        // Linux nvme_pci_setup_data_simple: prp2 = dma_addr + first_prp_len
        let r = prps_for_small_transfer(p, BusAddr(0x1200), 4096).unwrap();
        assert_eq!(
            r,
            Prps {
                prp1: 0x1200,
                prp2: 0x2000,
                list_bytes: 0
            }
        );
        let r = prps_for_small_transfer(p, BusAddr(0x1000), 8192).unwrap();
        assert_eq!(
            r,
            Prps {
                prp1: 0x1000,
                prp2: 0x2000,
                list_bytes: 0
            }
        );
        assert_eq!(
            prps_for_small_transfer(p, BusAddr(0x1000), 8193),
            Err(PrpError::ListRequired)
        );
        assert_eq!(
            prps_for_small_transfer(p, BusAddr(0x1000), 0),
            Err(PrpError::EmptySegment { index: 0 })
        );
    }

    #[test]
    fn list_chains_across_pages() {
        let p = PageSize::SHIFT_4K;
        // 514 pages of data: one in PRP1, 513 in the list = 511 + chain + 2.
        let len = 514 * 4096;
        let mut list = HostDma::new(vec![0u8; 2 * 4096], BusAddr(0x10_0000));
        let r = build_contiguous_prps(p, BusAddr(0x100_0000), len, Some(&mut list)).unwrap();
        assert_eq!(r.prp1, 0x100_0000);
        assert_eq!(r.prp2, 0x10_0000);
        assert_eq!(r.list_bytes, 514 * 8); // 513 entries + 1 chain pointer
        let chain = u64::from_le_bytes(list.bytes()[511 * 8..512 * 8].try_into().unwrap());
        assert_eq!(chain, 0x10_1000);
        let walked = walk_prps(p, r, len as u64, list.bytes(), 0x10_0000);
        assert_eq!(walked.len(), 514);
        assert_eq!(walked[513], (0x100_0000 + 513 * 4096, 4096));
        // Exactly 513 pages: 512 list entries fill one page with no chain
        // (Linux chains only when `i == PAGE_SIZE >> 3` and data remains).
        let r = build_contiguous_prps(p, BusAddr(0x100_0000), 513 * 4096, Some(&mut list)).unwrap();
        assert_eq!(r.list_bytes, 512 * 8);
        // Too small a list.
        let mut tiny = HostDma::new(vec![0u8; 64], BusAddr(0x10_0000));
        assert!(matches!(
            build_contiguous_prps(p, BusAddr(0), 100 * 4096, Some(&mut tiny)),
            Err(PrpError::ListTooSmall { .. })
        ));
    }

    #[test]
    fn misaligned_segments_rejected() {
        let p = PageSize::SHIFT_4K;
        let mut list = HostDma::new(vec![0u8; 4096], BusAddr(0x10_0000));
        let segs = [
            Segment::new(BusAddr(0x1000), 4096),
            Segment::new(BusAddr(0x5100), 4096),
        ];
        assert_eq!(
            build_prps(p, segs, Some(&mut list)),
            Err(PrpError::SegmentNotPageAligned { index: 1 })
        );
        let segs = [
            Segment::new(BusAddr(0x1000), 100),
            Segment::new(BusAddr(0x5000), 4096),
        ];
        assert_eq!(
            build_prps(p, segs, Some(&mut list)),
            Err(PrpError::SegmentNotPageAligned { index: 1 })
        );
        // Offset start is fine when the first segment ends on a page edge.
        let segs = [
            Segment::new(BusAddr(0x1100), 0xf00),
            Segment::new(BusAddr(0x5000), 4096),
        ];
        assert_eq!(
            build_prps(p, segs, Some(&mut list)).unwrap(),
            Prps {
                prp1: 0x1100,
                prp2: 0x5000,
                list_bytes: 0
            }
        );
    }

    #[test]
    fn sgl_single_and_list() {
        let one = build_sgl([Segment::new(BusAddr(0x1234), 100)], NoList).unwrap();
        assert_eq!(one.descriptor, SglDescriptor::data_block(0x1234, 100));
        let mut list = HostDma::new(vec![0u8; 64], BusAddr(0x2000));
        let segs = [
            Segment::new(BusAddr(0x1234), 100),
            Segment::new(BusAddr(0x9000), 4096),
        ];
        let s = build_sgl(segs, Some(&mut list)).unwrap();
        assert_eq!(s.descriptor, SglDescriptor::last_segment(0x2000, 2));
        assert_eq!(s.list_bytes, 32);
        let d1 = SglDescriptor::from_bytes(list.bytes()[16..32].try_into().unwrap());
        assert_eq!(d1, SglDescriptor::data_block(0x9000, 4096));
        let segs = [Segment::new(BusAddr(0), 1); 5];
        assert!(matches!(
            build_sgl(segs, Some(&mut list)),
            Err(PrpError::ListTooSmall { .. })
        ));
    }

    #[test]
    fn format_heuristic_matches_linux() {
        let p = PageSize::SHIFT_4K;
        let shape = |segments, bytes, first_offset, aligned| TransferShape {
            segments,
            bytes,
            first_offset,
            page_aligned_boundaries: aligned,
        };
        let t = SGL_THRESHOLD_DEFAULT;
        assert_eq!(
            choose_format(false, false, shape(1, 1 << 20, 0, true), p, t),
            TransferFormat::Prp
        );
        assert_eq!(
            choose_format(true, true, shape(1, 1 << 20, 0, true), p, t),
            TransferFormat::Prp
        );
        assert_eq!(
            choose_format(true, false, shape(2, 8192, 0, false), p, t),
            TransferFormat::Sgl
        );
        assert_eq!(
            choose_format(true, false, shape(1, 8192, 0, true), p, t),
            TransferFormat::Prp
        );
        assert_eq!(
            choose_format(true, false, shape(1, 65536, 0, true), p, t),
            TransferFormat::Sgl
        );
        assert_eq!(
            choose_format(true, false, shape(16, 65536, 0, true), p, t),
            TransferFormat::Prp
        );
        assert_eq!(
            choose_format(true, false, shape(16, 65536, 0, true), p, 0),
            TransferFormat::Prp
        );
        assert_eq!(
            choose_format(true, false, shape(2, 65536, 0, true), p, t),
            TransferFormat::Sgl
        );
    }

    fn segments_strategy() -> impl Strategy<Value = (u8, Vec<Segment>)> {
        (12u8..=14).prop_flat_map(|shift| {
            let page = 1u64 << shift;
            // first segment: offset + len, ends anywhere
            (0..page, 1u64..(page * 6), 0usize..5).prop_flat_map(move |(off, len, extra)| {
                let first_end = 0x10_0000 + off + len;
                let aligned_end = first_end.next_multiple_of(page);
                // If more segments follow, the first must end page aligned.
                let first_len = if extra > 0 {
                    aligned_end - 0x10_0000 - off
                } else {
                    len
                };
                let rest = prop::collection::vec(1u64..(page * 6), extra);
                rest.prop_map(move |lens| {
                    let mut segs = vec![Segment::new(BusAddr(0x10_0000 + off), first_len as usize)];
                    let mut next = 0x20_0000u64;
                    for (i, l) in lens.iter().enumerate() {
                        let l = if i + 1 < lens.len() {
                            l.next_multiple_of(page)
                        } else {
                            *l
                        };
                        segs.push(Segment::new(BusAddr(next), l as usize));
                        next += l.next_multiple_of(page) + page * 4;
                    }
                    (shift, segs)
                })
            })
        })
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 512 }, failure_persistence: None, ..ProptestConfig::default() })]

        /// The controller, walking PRP1/PRP2/list per the spec, visits
        /// exactly the pages of the transfer, in order.
        #[test]
        fn prps_describe_exactly_the_transfer((shift, segs) in segments_strategy(), list_off in 0u64..64) {
            let page = PageSize::from_shift(shift).unwrap();
            let total: u64 = segs.iter().map(|s| s.len as u64).sum();
            let list_base = 0x40_0000 + list_off * 8;
            let mut list = HostDma::new(vec![0u8; 8 * 4096], BusAddr(list_base));
            let prps = build_prps(page, segs.iter().copied(), Some(&mut list)).unwrap();
            let walked = walk_prps(page, prps, total, list.bytes(), list_base);
            let expected = expected_pages(page, &segs);
            prop_assert_eq!(walked, expected);
            let entries: u64 = segs.iter().map(|s| page.prp_entries(s.addr.0, s.len as u64)).sum();
            if entries <= 2 {
                prop_assert_eq!(prps.list_bytes, 0);
            } else {
                prop_assert!(prps.list_bytes >= (entries as usize - 1) * 8);
            }
        }

        #[test]
        fn prp_entry_count_formula(shift in 12u8..=16, off in 0u64..65536, len in 1u64..(1 << 22)) {
            let page = PageSize::from_shift(shift).unwrap();
            let off = off & page.mask();
            let n = page.prp_entries(0x10_0000 + off, len);
            // brute force
            let mut a = off;
            let mut rem = len;
            let mut k = 0;
            while rem > 0 {
                let c = (page.bytes() - (a & page.mask())).min(rem);
                a += c;
                rem -= c;
                k += 1;
            }
            prop_assert_eq!(n, k);
        }

        #[test]
        fn sgl_lists_every_segment(n in 2usize..40, lens in prop::collection::vec(1u32..1_000_000, 40)) {
            let segs: Vec<Segment> = (0..n).map(|i| Segment::new(BusAddr(0x1000 * (i as u64 + 1) * 4096), lens[i] as usize)).collect();
            let mut list = HostDma::new(vec![0u8; 40 * 16], BusAddr(0x80_0000));
            let s = build_sgl(segs.iter().copied(), Some(&mut list)).unwrap();
            prop_assert_eq!(s.descriptor, SglDescriptor::last_segment(0x80_0000, n as u32));
            for (i, seg) in segs.iter().enumerate() {
                let d = SglDescriptor::from_bytes(list.bytes()[i * 16..i * 16 + 16].try_into().unwrap());
                prop_assert_eq!(d, SglDescriptor::data_block(seg.addr.0, seg.len as u32));
            }
        }
    }
}
