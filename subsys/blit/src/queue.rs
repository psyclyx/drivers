//! Mapping leases. As with Linux dma-resv a write waits for all prior
//! readers, while independent reads can overlap. The embedding chooses
//! when to retry a conflicting request.
use crate::{
    Address, Error, Layout, Planes, Result, Storage,
    image::{overlaps, resolve},
};
use hw::{
    Barrier, DmaBuffer, Fence, Segment,
    dma::memory::{Mappable, Memory},
};

/// CPU-side operations common to image engine drivers.
pub trait Engine<const N: usize> {
    /// Storage backing the image pool.
    type Buffer: Memory;
    /// Restricted access to the pool.
    fn buffers(&mut self) -> Client<'_, Self::Buffer, N>;
    /// The job still owns hardware access to its images.
    fn active(&self, ticket: Ticket) -> bool;
}
/// Access required for an image or auxiliary table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Device input.
    Read,
    /// Device writeback, including read-modify-write.
    Write,
}
/// One hardware slot and its monotonic generation. A ticket is scoped
/// to the controller which issued it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    origin: u64,
    generation: u64,
    index: u8,
}
impl Ticket {
    /// Hardware slot.
    #[inline]
    pub const fn index(self) -> usize {
        self.index as usize
    }
    /// One-hot slot mask.
    #[inline]
    pub const fn bit(self) -> u64 {
        1 << self.index
    }
    /// Submission sequence, preserved across reset.
    #[inline]
    pub const fn generation(self) -> u64 {
        self.generation
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Claims {
    pub(crate) readers: u64,
    pub(crate) writers: u64,
}
impl Claims {
    #[inline]
    const fn all(self) -> u64 {
        self.readers | self.writers
    }
    #[inline]
    pub(crate) fn add(&mut self, busy: Self, mask: u64, access: Access) -> Result<()> {
        let other = match access {
            Access::Read => busy.writers,
            Access::Write => busy.all(),
        };
        if mask & other != 0 {
            return Err(Error::Busy);
        }
        if mask & self.writers != 0 || access == Access::Write && mask & self.readers != 0 {
            return Err(Error::Overlap);
        }
        match access {
            Access::Read => self.readers |= mask,
            Access::Write => self.writers |= mask,
        }
        Ok(())
    }
}
#[derive(Clone, Copy)]
struct Live {
    ticket: Ticket,
    claims: Claims,
}
/// Require all active planes to use the same protection domain.
pub(crate) fn protected(mask: u64, leased: u64, allowed: bool) -> Result<bool> {
    let secure = mask & leased;
    if secure != 0 && (!allowed || secure != mask) {
        return Err(Error::Protection);
    }
    Ok(secure != 0)
}
/// Owns up to 64 independent DMA mappings and tracks up to 64 live jobs.
/// Repeated references to an input share one read lease per job.
pub struct Pool<D, const N: usize, const S: usize> {
    buffers: [D; N],
    regions: [Segment; N],
    protected: u64,
    live: [Option<Live>; S],
    busy: Claims,
    pending: u64,
    serial: u64,
}
impl<D: Memory, const N: usize, const S: usize> Pool<D, N, S> {
    /// Validate all DMA intervals against the inclusive address limit.
    /// The embedding must ensure distinct IOVAs do not alias physically.
    pub fn new(buffers: [D; N], last: u64) -> Result<Self> {
        if N == 0 {
            return Err(Error::Capacity);
        }
        Self::for_stream(buffers, last)
    }

    /// Construct a pool for live streams with optional DMA. Empty pools
    /// can issue tickets and reserve slots but reject every image binding.
    /// Ticket identity remains scoped to the issuing controller.
    pub fn for_stream(buffers: [D; N], last: u64) -> Result<Self> {
        if N > 64 || !(1..=64).contains(&S) {
            return Err(Error::Capacity);
        }
        let mut regions = [Segment::default(); N];
        let mut protected = 0;
        for (i, d) in buffers.iter().enumerate() {
            let s = Segment::new(
                d.iova(),
                u32::try_from(d.bytes()).map_err(|_| Error::Mapping)?,
            );
            resolve(s, 0, s.len, 1)?;
            if s.end() - 1 > last {
                return Err(Error::Mapping);
            }
            if regions[..i].iter().any(|&r| overlaps(s, r)) {
                return Err(Error::Overlap);
            }
            regions[i] = s;
            if d.is_protected() {
                protected |= 1 << i;
            }
        }
        Ok(Self {
            buffers,
            regions,
            protected,
            live: [None; S],
            busy: Claims::default(),
            pending: 0,
            serial: 0,
        })
    }
    /// Check a separate command buffer against the image mappings.
    pub fn check_disjoint(&self, other: Segment) -> Result<()> {
        resolve(other, 0, other.len, 1)?;
        if self.regions.iter().any(|&s| overlaps(s, other)) {
            return Err(Error::Overlap);
        }
        Ok(())
    }
    /// All idle and leased mappings. Calling this never accesses memory.
    #[inline]
    pub const fn regions(&self) -> &[Segment; N] {
        &self.regions
    }
    /// Borrow CPU access to idle allocations.
    #[inline]
    pub fn client(&mut self) -> Client<'_, D, N> {
        Client {
            buffers: &mut self.buffers,
            regions: &self.regions,
            busy: self.busy.all(),
        }
    }
    /// Mask of slots owned by the device.
    #[inline]
    pub const fn pending(&self) -> u64 {
        self.pending
    }
    /// Current owner of a hardware slot.
    #[inline]
    pub fn ticket(&self, slot: usize) -> Option<Ticket> {
        self.live.get(slot)?.map(|v| v.ticket)
    }
    /// Ticket still corresponds to a pending job.
    #[inline]
    pub fn active(&self, ticket: Ticket) -> bool {
        self.ticket(ticket.index()) == Some(ticket)
    }
    /// Begin a transaction. Until publication, dropping it has no side
    /// effects on leases, generations or DMA visibility.
    #[inline]
    pub fn plan(&mut self, slot: usize) -> Result<Plan<'_, D, N, S>> {
        if slot >= S {
            return Err(Error::Index);
        }
        if self.live[slot].is_some() {
            return Err(Error::Busy);
        }
        let ticket = Ticket {
            origin: self.regions.first().map_or(u64::MAX, |s| s.addr.0),
            generation: self.serial.checked_add(1).ok_or(Error::Exhausted)?,
            index: slot as u8,
        };
        Ok(Plan {
            pool: self,
            ticket,
            claims: Claims::default(),
        })
    }
    /// Release a job after confirming completion or cancellation in
    /// hardware. Other readers keep their buffers leased.
    #[inline]
    pub fn complete<B: Barrier + ?Sized>(&mut self, b: &B, ticket: Ticket) -> Result<()> {
        if !self.active(ticket) {
            return Err(Error::Stale);
        }
        let done = self.live[ticket.index()].take().ok_or(Error::Stale)?.claims;
        self.pending &= !ticket.bit();
        self.busy.writers &= !done.writers;
        self.busy.readers &= !done.readers;
        if self.pending != 0 && done.readers != 0 {
            for job in self.live.iter().flatten() {
                self.busy.readers |= job.claims.readers;
            }
        }
        self.reclaim(b, done.all() & !self.busy.all());
        Ok(())
    }
    fn reclaim<B: Barrier + ?Sized>(&self, b: &B, mut mask: u64) {
        b.fence(Fence::DmaRead);
        while mask != 0 {
            let d = &self.buffers[mask.trailing_zeros() as usize];
            d.invalidate(0, d.bytes());
            mask &= mask - 1;
        }
    }
    /// Revoke all leases only after confirmed device quiescence.
    pub fn reset<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.reclaim(b, self.busy.all());
        self.live.fill(None);
        self.busy = Claims::default();
        self.pending = 0;
    }
    /// Return the owned mappings. No implicit device shutdown occurs.
    pub fn into_buffers(self) -> [D; N] {
        self.buffers
    }
}
impl<D: DmaBuffer, const N: usize> Pool<D, N, 1> {
    /// Loan part of a leased input mapping to a hardware-synchronized
    /// producer. Available only on single-slot queues, where no other
    /// job can share the mapping. The caller must use the exact range
    /// validated for the peer and hold the borrow through producer
    /// quiescence. This is device access only, under a hardware flow
    /// control protocol. CPU accesses remain forbidden until completion.
    pub fn input_view(
        &mut self,
        ticket: Ticket,
        at: Address,
        len: u32,
    ) -> Result<hw::dma::View<'_, D>> {
        if !self.active(ticket) {
            return Err(Error::Stale);
        }
        let i = usize::from(at.buffer);
        let storage = self.buffers.get_mut(i).ok_or(Error::Index)?;
        if self.busy.readers & (1 << i) == 0 {
            return Err(Error::Busy);
        }
        resolve(self.regions[i], at.offset, len, 1)?;
        hw::dma::View::new(storage, at.offset as usize, len as usize).ok_or(Error::Mapping)
    }
}
/// Staged image accesses for one job. Successful calls accumulate
/// leases, and a rejected binding leaves earlier bindings intact.
pub struct Plan<'a, D, const N: usize, const S: usize> {
    pool: &'a mut Pool<D, N, S>,
    ticket: Ticket,
    claims: Claims,
}
impl<D: Memory, const N: usize, const S: usize> Plan<'_, D, N, S> {
    /// Slot number chosen by the engine.
    pub const fn slot(&self) -> usize {
        self.ticket.index()
    }
    #[inline]
    fn locate(&self, a: Address, bytes: u32, align: u32) -> Result<Segment> {
        let region = *self
            .pool
            .regions
            .get(a.buffer as usize)
            .ok_or(Error::Index)?;
        resolve(region, a.offset, bytes, align)
    }
    /// Resolve one contiguous buffer such as a filter table.
    #[inline]
    pub fn bind(&mut self, a: Address, bytes: u32, align: u32, access: Access) -> Result<Segment> {
        let s = self.locate(a, bytes, align)?;
        protected(1 << a.buffer, self.pool.protected, false)?;
        self.claims.add(self.pool.busy, 1 << a.buffer, access)?;
        Ok(s)
    }
    /// Resolve every active ordinary plane atomically. Separate planes can share
    /// one allocation when their actual byte ranges are disjoint.
    #[inline]
    pub fn image(&mut self, data: Storage, layout: Layout, access: Access) -> Result<Planes> {
        self.planes(data, layout, access, false)
            .map(|(planes, _)| planes)
    }
    /// Resolve one image and report whether the engine must enable
    /// protection for that layer. All active planes must agree. An
    /// ordinary image can share the same job as a protected image
    /// when supported by the engine and its security policy.
    #[inline]
    pub fn layer(
        &mut self,
        data: Storage,
        layout: Layout,
        access: Access,
    ) -> Result<(Planes, bool)> {
        self.planes(data, layout, access, true)
    }
    #[inline]
    fn planes(
        &mut self,
        data: Storage,
        layout: Layout,
        access: Access,
        allow_protected: bool,
    ) -> Result<(Planes, bool)> {
        let (planes, mask) = match data {
            Storage::Packed(a) => {
                let region = self.locate(a, layout.total, 1)?;
                (layout.packed(region)?, 1u64 << a.buffer)
            }
            Storage::Split(addresses) => {
                layout.check()?;
                let mut segments = [Segment::default(); 4];
                let mut mask = 0;
                for (i, &a) in addresses.iter().enumerate() {
                    if layout.bytes[i] == 0 {
                        continue;
                    }
                    let plane = self.locate(a, layout.bytes[i], layout.align[i])?;
                    if segments[..i].iter().any(|&p| overlaps(p, plane)) {
                        return Err(Error::Overlap);
                    }
                    segments[i] = plane;
                    mask |= 1u64 << a.buffer;
                }
                (
                    Planes {
                        segments,
                        pitch: layout.pitch,
                    },
                    mask,
                )
            }
        };
        let secure = protected(mask, self.pool.protected, allow_protected)?;
        self.claims.add(self.pool.busy, mask, access)?;
        Ok((planes, secure))
    }
    /// Transfer ownership and synchronize mappings before issuing the
    /// command. Sources already held by other jobs stay device-owned.
    #[inline]
    pub fn publish<B: Barrier + ?Sized>(self, b: &B) -> Ticket {
        let pool = self.pool;
        let mut mask = self.claims.all() & !pool.busy.all();
        while mask != 0 {
            let d = &pool.buffers[mask.trailing_zeros() as usize];
            d.clean(0, d.bytes());
            mask &= mask - 1;
        }
        b.fence(Fence::DmaWrite);
        pool.live[self.ticket.index()] = Some(Live {
            ticket: self.ticket,
            claims: self.claims,
        });
        pool.serial = self.ticket.generation;
        pool.pending |= self.ticket.bit();
        pool.busy.writers |= self.claims.writers;
        pool.busy.readers |= self.claims.readers;
        self.ticket
    }
}
/// Restricted CPU view of the engine's buffer pool. CPU operations
/// require [`Mappable`] and check the backing of each mixed allocation.
///
/// ```compile_fail
/// use blit::{Address, Client};
/// use hw::dma::memory::Protected;
/// fn stage(mut client:Client<'_,Protected<()>,1>) {
///     client.clear(Address::base(0),4).unwrap();
/// }
/// ```
pub struct Client<'a, D, const N: usize> {
    buffers: &'a mut [D; N],
    regions: &'a [Segment; N],
    busy: u64,
}
impl<D: Memory, const N: usize> Client<'_, D, N> {
    /// Buffers still in device use.
    #[inline]
    pub const fn busy(&self) -> u64 {
        self.busy
    }
    /// Physical extent in the device's address space.
    pub fn region(&self, id: u8) -> Result<Segment> {
        self.regions.get(id as usize).copied().ok_or(Error::Index)
    }
    /// Whether a buffer is owned by the secure allocator.
    pub fn is_protected(&self, id: u8) -> Result<bool> {
        Ok(self
            .buffers
            .get(usize::from(id))
            .ok_or(Error::Index)?
            .is_protected())
    }
}
impl<D: Mappable, const N: usize> Client<'_, D, N> {
    fn idle(&self, at: Address, n: usize) -> Result<usize> {
        let r = self.region(at.buffer)?;
        if self.busy & (1 << at.buffer) != 0 {
            return Err(Error::Busy);
        }
        if at.offset > r.len || n > (r.len - at.offset) as usize {
            return Err(Error::Mapping);
        }
        Ok(at.buffer as usize)
    }
    /// Write idle bytes. Publication synchronizes writes for the device.
    #[inline]
    pub fn write(&mut self, at: Address, bytes: &[u8]) -> Result<()> {
        let i = self.idle(at, bytes.len())?;
        self.buffers[i]
            .mapping_mut()
            .ok_or(Error::Protection)?
            .write_bytes(at.offset as usize, bytes);
        Ok(())
    }
    /// Read idle bytes. Completion synchronizes writes for the CPU.
    #[inline]
    pub fn read(&self, at: Address, bytes: &mut [u8]) -> Result<()> {
        let i = self.idle(at, bytes.len())?;
        self.buffers[i]
            .mapping()
            .ok_or(Error::Protection)?
            .read_bytes(at.offset as usize, bytes);
        Ok(())
    }
    /// Clear an idle interval.
    pub fn clear(&mut self, at: Address, n: usize) -> Result<()> {
        let i = self.idle(at, n)?;
        self.buffers[i]
            .mapping_mut()
            .ok_or(Error::Protection)?
            .zero(at.offset as usize, n);
        Ok(())
    }
}
