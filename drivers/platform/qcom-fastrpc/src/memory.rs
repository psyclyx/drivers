//! Host DMA registrations and visibility rules.
//!
//! linux: fastrpc_mmap_create, fastrpc_mmap_free, get_args, put_args.
//! VM assignments and IOMMU programming are performed by the host.
use crate::{
    Config, Mapping, Result, Session, Slot, Space, Ticket,
    error::{AUTHORITY, BUSY, FD, MEMORY, RANGE, SESSION, SLOT},
};
use fastrpc::{PAGE, Page};
use hw::{Barrier, DmaBuffer, Fence};
/// Long-lived remote use of a registered DMA region. A job claim and
/// a returned-handle dependency can coexist with a mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lease {
    /// No persistent use.
    Free,
    /// Dynamic process memory, released with its process.
    Process,
    /// Static remote heap, retained across process release.
    Persistent,
    /// Mapping removed, waiting for the protected heap release.
    Protected,
    /// Live DSP mapping.
    Mapped {
        /// Original API and flags.
        mapping: Mapping,
        /// Returned DSP alias or token.
        alias: u64,
    },
}
// Physical heaps have no CPU mapping after the grant. Keeping only
// the checked page makes cache operations on delegated data impossible.
enum Storage<D> {
    Dma(D),
    Remote(Page),
}
/// Dedicated, pinned region associated with one host process. The
/// optional descriptor must be positive and unique in this session.
/// The whole region including page padding is visible to firmware.
#[must_use]
pub struct Region<D> {
    pub(crate) owner: usize,
    data: Storage<D>,
    pub(crate) fd: Option<i32>,
    pub(crate) alias: u64,
    pub(crate) lease: Lease,
    pub(crate) claim: Option<Ticket>,
    pub(crate) retained: bool,
}
impl<D: DmaBuffer> Region<D> {
    /// Use the DMA address as an opaque page-aligned argument alias.
    pub fn new(owner: usize, data: D, fd: Option<i32>) -> Self {
        Self {
            owner,
            fd,
            alias: data.bus_addr().0,
            data: Storage::Dma(data),
            lease: Lease::Free,
            claim: None,
            retained: false,
        }
    }
    /// Register a physical heap already granted to the remote VMs.
    /// This is a descriptor only. The caller retains the pinned
    /// allocation and VM grants until the lease and claim both end.
    /// The peer receives the untagged physical page even if regular
    /// arguments use a context bank. Use only for static service
    /// creation or a [fastrpc::service::Pages::RemoteHeap] mapping.
    /// Linux adsprpc.c, fastrpc_init_create_static_process.
    pub const fn remote_heap(owner: usize, physical: Page) -> Self {
        Self {
            owner,
            data: Storage::Remote(physical),
            fd: None,
            alias: physical.address(),
            lease: Lease::Free,
            claim: None,
            retained: false,
        }
    }
    /// Physical page for a delegated heap. This conveys no access to
    /// the underlying allocation.
    pub const fn physical_heap(&self) -> Option<Page> {
        match self.data {
            Storage::Remote(page) => Some(page),
            Storage::Dma(_) => None,
        }
    }
    /// Override the alias, for example when a process uses a separate
    /// virtual address for the same region. Its page offset must be zero.
    pub const fn with_alias(mut self, alias: u64) -> Self {
        self.alias = alias;
        self
    }
    /// Long-lived ownership.
    pub const fn lease(&self) -> Lease {
        self.lease
    }
    /// Remote may still hold a DMA handle for this region.
    pub const fn retained(&self) -> bool {
        self.retained
    }
    /// True until the owning ticket is retired or cancelled.
    pub const fn claimed(&self) -> bool {
        self.claim.is_some()
    }
    pub(crate) const fn busy(&self) -> bool {
        self.claimed() || self.retained
    }
    pub(crate) fn available(&self) -> bool {
        self.lease == Lease::Free && !self.busy()
    }
    pub(crate) fn page(&self, space: Space) -> Result<Page> {
        mapping(self.dma()?, space)
    }
    pub(crate) fn extent(&self, space: Space) -> Result<Page> {
        match &self.data {
            Storage::Remote(page) => Ok(*page),
            Storage::Dma(data) => mapping(data, space),
        }
    }
    pub(crate) fn bytes(&self) -> u64 {
        match &self.data {
            Storage::Remote(page) => page.size(),
            Storage::Dma(data) => data.len() as u64,
        }
    }
    pub(crate) fn dma(&self) -> Result<&D> {
        match &self.data {
            Storage::Remote(_) => Err(AUTHORITY),
            Storage::Dma(data) => Ok(data),
        }
    }
    pub(crate) fn dma_mut(&mut self) -> Result<&mut D> {
        match &mut self.data {
            Storage::Remote(_) => Err(AUTHORITY),
            Storage::Dma(data) => Ok(data),
        }
    }
    pub(crate) fn publish(&self) {
        if let Storage::Dma(data) = &self.data {
            data.sync_for_device(0, data.len());
        }
    }
    pub(crate) fn acquire(&self) {
        if let Storage::Dma(data) = &self.data {
            data.sync_for_cpu(0, data.len());
        }
    }
    /// Return an idle region. The caller separately revokes any VM or
    /// IOMMU grants before reusing the memory for another client.
    /// Delegated heaps have no local buffer and always return Err.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.available()
            && let Storage::Dma(data) = self.data
        {
            Ok(data)
        } else {
            Err(self)
        }
    }
    pub(crate) fn reset(&mut self) {
        if !self.available() {
            self.acquire();
        }
        self.lease = Lease::Free;
        self.claim = None;
        self.retained = false;
    }
    pub(crate) fn window(&self, offset: usize, len: usize) -> Result<()> {
        if self.busy() || !matches!(self.lease, Lease::Free | Lease::Mapped { .. }) {
            return Err(BUSY);
        }
        let capacity = self.dma()?.len();
        offset
            .checked_add(len)
            .filter(|end| *end <= capacity)
            .map(|_| ())
            .ok_or(RANGE)
    }
    pub(crate) fn write(
        &mut self,
        h: &(impl Barrier + ?Sized),
        offset: usize,
        src: &[u8],
    ) -> Result<()> {
        self.window(offset, src.len())?;
        if !src.is_empty() {
            let data = self.dma_mut()?;
            data.write_bytes(offset, src);
            data.sync_for_device(offset, src.len());
            h.fence(Fence::DmaWrite);
        }
        Ok(())
    }
    pub(crate) fn read(
        &self,
        h: &(impl Barrier + ?Sized),
        offset: usize,
        dst: &mut [u8],
    ) -> Result<()> {
        self.window(offset, dst.len())?;
        if !dst.is_empty() {
            let data = self.dma()?;
            data.sync_for_cpu(offset, dst.len());
            h.fence(Fence::DmaRead);
            data.read_bytes(offset, dst);
        }
        Ok(())
    }
}
pub(crate) fn mapping(d: &impl DmaBuffer, space: Space) -> Result<Page> {
    space
        .region(d.bus_addr().0, d.len() as u64)
        .map_err(|_| MEMORY)
}
/// Host-owned, fixed-capacity channel storage. All workspace and
/// registered mappings must be dedicated, page aligned and disjoint.
pub struct Buffers<'a, 'r, D> {
    /// Process identities and assigned address spaces.
    pub sessions: &'a mut [Session],
    /// Pinned allocations. May be empty for purely inline calls.
    pub regions: &'a mut [Region<D>],
    /// One metadata and inline-data allocation per concurrent job.
    pub slots: &'a mut [Slot<'r, D>],
}
impl<D: DmaBuffer> Buffers<'_, '_, D> {
    fn window(&self, index: usize) -> Result<Page> {
        let space = |owner: usize| {
            self.sessions
                .get(owner)
                .map(|s| s.identity.space)
                .ok_or(SESSION)
        };
        if let Some(region) = self.regions.get(index) {
            region.extent(space(region.owner)?)
        } else {
            let slot = &self.slots[index - self.regions.len()];
            mapping(&slot.data, space(slot.owner)?)
        }
    }
    pub(crate) fn validate(&self, cfg: Config) -> Result<()> {
        let ids = usize::from(cfg.protocol.slots());
        if self.slots.is_empty()
            || self.slots.len() > ids.saturating_sub(usize::from(cfg.first_slot))
            || cfg.pending == 0
        {
            return Err(SLOT);
        }
        if self.sessions.is_empty() {
            return Err(SESSION);
        }
        for (i, s) in self.sessions.iter().enumerate() {
            s.validate(cfg.protocol)?;
            if !self.slots.iter().any(|slot| slot.owner == i)
                || self.sessions[..i].iter().any(|prev| {
                    prev.identity.client == s.identity.client
                        && prev.identity.secondary == s.identity.secondary
                })
            {
                return Err(SESSION);
            }
        }
        for (i, m) in self.regions.iter().enumerate() {
            if !m.available()
                || !m.alias.is_multiple_of(PAGE)
                || m.alias.checked_add(m.bytes()).is_none()
                || m.physical_heap().is_some_and(|p| p.address() != m.alias)
            {
                return Err(MEMORY);
            }
            if let Some(fd) = m.fd
                && (fd <= 0
                    || self.regions[..i]
                        .iter()
                        .any(|prev| prev.owner == m.owner && prev.fd == Some(fd)))
            {
                return Err(FD);
            }
        }
        for slot in self.slots.iter() {
            if slot.job.is_some() {
                return Err(BUSY);
            }
        }
        let count = self
            .regions
            .len()
            .checked_add(self.slots.len())
            .ok_or(MEMORY)?;
        for i in 0..count {
            let a = self.window(i)?;
            for j in 0..i {
                if a.overlaps(self.window(j)?) {
                    return Err(MEMORY);
                }
            }
        }
        Ok(())
    }

    pub(crate) fn release_claims(&mut self, ticket: Ticket) {
        for region in self.regions.iter_mut().filter(|m| m.claim == Some(ticket)) {
            region.claim = None;
        }
    }
}
