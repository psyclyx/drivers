//! Independent decompression command slots. linux: eh_setup_dcmd,
//! eh_read_dcmd_status and eh_decompress_page.
use crate::{
    Error, Fault, Invalid, PAGE, Result,
    queue::{overlaps, span, valid},
    regs::{
        DCMD_BUF0, DCMD_BUF1, DCMD_BUF2, DCMD_BUF3, DCMD_CSIZE, DCMD_DEST, DCMD_RES, HWFEATURES2,
        PENDING, RESULT, STRIDE, status,
    },
    wire::{self, MAX_COMMANDS},
};
use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment, TagSet};
/// One cache line per status result to avoid invalidating another live slot.
pub const RESULT_BYTES: usize = 64;
/// Compressed bytes. For a mapped block the caller owns synchronization
/// and pins its rounded extent until the command is complete.
#[derive(Clone, Copy, Debug)]
pub enum Source<'a> {
    /// DMA-capable block. Provide an aligned allocation covering at
    /// least the next power of two, with a 64-byte minimum.
    Mapped(Segment),
    /// Copy into the command's page-aligned staging slot.
    Bytes(&'a [u8]),
}
/// Opaque handle for one generation of a DCMD bank.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Command {
    index: u8,
    generation: u32,
}
impl Command {
    /// Selected physical command bank.
    pub const fn index(self) -> u8 {
        self.index
    }
}
pub(crate) struct Commands<D> {
    pub(crate) bounce: D,
    pub(crate) results: Option<D>,
    pub(crate) result_supported: bool,
    active: TagSet<u8>,
    generation: [u32; MAX_COMMANDS as usize],
    // Reject overlapping command destinations and source/destination races.
    sources: [Segment; MAX_COMMANDS as usize],
    pages: [Segment; MAX_COMMANDS as usize],
}
impl<D: DmaBuffer> Commands<D> {
    pub(crate) fn new(bounce: D, results: Option<D>, n: u8) -> Result<Self> {
        if n == 0
            || n > MAX_COMMANDS
            || !valid(&bounce, PAGE * usize::from(n), PAGE as u64)
            || results
                .as_ref()
                .is_some_and(|d| !valid(d, RESULT_BYTES * usize::from(n), RESULT_BYTES as u64))
        {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        Ok(Self {
            bounce,
            results,
            result_supported: false,
            active: TagSet::with_count(u32::from(n)),
            generation: [0; MAX_COMMANDS as usize],
            sources: [Segment::default(); MAX_COMMANDS as usize],
            pages: [Segment::default(); MAX_COMMANDS as usize],
        })
    }
    pub(crate) fn regions(&self) -> [Option<Segment>; 2] {
        let n = self.active.usable().count_ones() as usize;
        [
            Some(span(&self.bounce, n * PAGE)),
            self.results.as_ref().map(|d| span(d, n * RESULT_BYTES)),
        ]
    }
    pub(crate) fn reset(&mut self) {
        self.active.release_mask(u8::MAX);
    }
    pub(crate) fn count(&self) -> u32 {
        self.active.len()
    }
    pub(crate) fn destination_overlaps(&self, s: Segment) -> bool {
        (0..MAX_COMMANDS)
            .any(|i| self.active.is_reserved(i) && overlaps(self.pages[usize::from(i)], s))
    }
    pub(crate) fn submit(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        src: Source<'_>,
        dst: Segment,
        hash: Option<u32>,
    ) -> Result<Option<Command>> {
        if !wire::page(dst) {
            return Err(Error::Invalid(Invalid::Page));
        }
        if self.destination_overlaps(dst)
            || (0..MAX_COMMANDS)
                .any(|i| self.active.is_reserved(i) && overlaps(self.sources[usize::from(i)], dst))
        {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        let index = self.active.free().trailing_zeros() as u8;
        if index >= MAX_COMMANDS {
            return Ok(None);
        }
        let i = usize::from(index);
        let off = i * PAGE;
        let compressed = match src {
            Source::Mapped(s) => s,
            Source::Bytes(bytes) => {
                if bytes.is_empty() || bytes.len() > PAGE {
                    return Err(Error::Invalid(Invalid::Source));
                }
                Segment::new(self.bounce.bus_addr_at(off), bytes.len() as u32)
            }
        };
        let input = wire::source(compressed).ok_or(Error::Invalid(Invalid::Source))?;
        let extent = Segment::new(compressed.addr, compressed.len.next_power_of_two().max(64));
        if overlaps(extent, dst) || self.destination_overlaps(extent) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        let size =
            wire::csize(compressed.len as u16, hash).ok_or(Error::Invalid(Invalid::Source))?;
        let old = status(m, DCMD_DEST.at(i, STRIDE))?;
        if old & PENDING == PENDING {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if let Source::Bytes(bytes) = src {
            self.bounce.write_bytes(off, bytes);
            self.bounce.sync_for_device(off, extent.len as usize);
        }
        let result = if let Some(d) = &mut self.results {
            let r = i * RESULT_BYTES;
            d.write_u64_le(r, PENDING);
            d.sync_for_device(r, RESULT_BYTES);
            RESULT | d.bus_addr_at(r).0
        } else {
            0
        };
        if !self.active.reserve_tag(index) {
            return Err(Error::Invalid(Invalid::Tag));
        }
        self.generation[i] = self.generation[i].wrapping_add(1);
        self.sources[i] = extent;
        self.pages[i] = dst;
        m.write(DCMD_CSIZE.at(i, STRIDE), size);
        if self.result_supported {
            m.write(DCMD_RES.at(i, STRIDE), result);
        }
        m.write(DCMD_BUF0.at(i, STRIDE), input);
        for r in [DCMD_BUF1, DCMD_BUF2, DCMD_BUF3] {
            m.write(r.at(i, STRIDE), 0);
        }
        h.fence(Fence::DmaWrite);
        m.write(DCMD_DEST.at(i, STRIDE), dst.addr.0 | PENDING);
        Ok(Some(Command {
            index,
            generation: self.generation[i],
        }))
    }
    fn valid(&self, tag: Command) -> bool {
        self.active.is_reserved(tag.index)
            && self.generation[usize::from(tag.index)] == tag.generation
    }
    pub(crate) fn poll(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        tag: Command,
    ) -> Result<bool> {
        if !self.valid(tag) {
            return Err(Error::Invalid(Invalid::Tag));
        }
        let i = usize::from(tag.index);
        let word = if let Some(d) = &self.results {
            // A missing device can no longer post a final status word.
            status(m, HWFEATURES2)?;
            let r = i * RESULT_BYTES;
            d.sync_for_cpu(r, RESULT_BYTES);
            d.read_u64_le(r)
        } else {
            status(m, DCMD_DEST.at(i, STRIDE))?
        };
        let state = ((word >> 1) & 7) as u8;
        if state == 7 {
            return Ok(false);
        }
        if !matches!(state, 1 | 4 | 6) {
            return Err(Error::Device(Fault::Decompression(state)));
        }
        h.fence(Fence::DmaRead);
        self.active.release(tag.index);
        if state == 1 {
            Ok(true)
        } else {
            Err(Error::Device(Fault::Decompression(state)))
        }
    }
}
