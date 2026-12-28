//! Physical allocation contracts. The secure channel receives the host
//! region, never an arbitrary address decoded from a packet.
use crate::{Block, Key, Owner, Policy, Profile};
use hw::DmaBuffer;
use scm::memory::Region;
/// Provider of disjoint, physically contiguous DMA allocations.
/// Returned buffers must use physical addresses throughout their lifetime.
/// A provider may choose a separate reserved pool per client key.
pub trait Pool {
    /// Stable allocation handle.
    type Buffer: DmaBuffer;
    /// Return an exclusive allocation covering at least `len` bytes, or
    /// `None` if it cannot be supplied. Align the base to `align` bytes.
    fn take(&mut self, key: Key, len: usize, align: usize) -> Option<Self::Buffer>;
    /// Return a host-owned allocation to its original pool.
    fn put(&mut self, key: Key, buffer: Self::Buffer);
}
/// One preallocated region for a fixed pool.
pub struct Reservation<D> {
    key: Key,
    buffer: Option<D>,
}
impl<D> Reservation<D> {
    /// Reserve an exclusive region for a particular client.
    pub const fn new(key: Key, buffer: D) -> Self {
        Self {
            key,
            buffer: Some(buffer),
        }
    }
    /// Consume a returned reservation. An active lease leaves it empty.
    pub fn into_buffer(self) -> Option<D> {
        self.buffer
    }
}
/// Preallocated alternative to an allocator. Use one reservation per
/// key. Retain the same slice for the lifetime of the server.
pub struct Fixed<'a, D>(&'a mut [Reservation<D>]);
impl<'a, D> Fixed<'a, D> {
    /// Bind disjoint unique reservations.
    pub fn new(entries: &'a mut [Reservation<D>]) -> Option<Self> {
        for (i, r) in entries.iter().enumerate() {
            if entries[..i].iter().any(|v| v.key == r.key) {
                return None;
            }
        }
        Some(Self(entries))
    }
    /// Number of unleased regions.
    pub fn available(&self) -> usize {
        self.0.iter().filter(|e| e.buffer.is_some()).count()
    }
}
impl<D: DmaBuffer> Pool for Fixed<'_, D> {
    type Buffer = D;
    fn take(&mut self, key: Key, len: usize, align: usize) -> Option<D> {
        let slot = self.0.iter_mut().find(|v| v.key == key)?;
        let d = slot.buffer.as_ref()?;
        if !align.is_power_of_two() || d.len() < len || !d.bus_addr().is_aligned(align as u64) {
            return None;
        }
        slot.buffer.take()
    }
    fn put(&mut self, key: Key, buffer: D) {
        if let Some(slot) = self
            .0
            .iter_mut()
            .find(|v| v.key == key && v.buffer.is_none())
        {
            slot.buffer = Some(buffer);
        }
    }
}
/// Allocation record retained during grants, retries and handback.
pub struct Lease<D> {
    pub(crate) buffer: D,
    pub(crate) block: Block,
    pub(crate) region: Region,
    pub(crate) owner: Owner,
}
impl<D> Lease<D> {
    /// Payload exposed through QMI. Excludes padding and guard.
    pub const fn block(&self) -> Block {
        self.block
    }
    /// Full VM assignment, including zeroed page padding.
    pub const fn region(&self) -> Region {
        self.region
    }
    /// Last confirmed owner. Consult [`crate::Controller::uncertain`]
    /// before relying on this value.
    pub const fn owner(&self) -> Owner {
        self.owner
    }
}
/// Persistent client storage. Do not drop while a lease exists.
pub struct Client<A, D> {
    pub(crate) profile: Profile<A>,
    pub(crate) lease: Option<Lease<D>>,
    pub(crate) sequence: Option<u32>,
    pub(crate) shared: bool,
    pub(crate) offer: Option<u32>,
}
impl<A: Copy, D> Client<A, D> {
    /// Configure one empty client.
    pub const fn new(profile: Profile<A>) -> Self {
        Self {
            profile,
            lease: None,
            sequence: None,
            shared: false,
            offer: None,
        }
    }
    /// Keep host access to the memory while the remote VM has it, for a
    /// client that exchanges data through it. See
    /// [`crate::Controller::shared`].
    #[must_use]
    pub const fn shared(mut self) -> Self {
        self.shared = true;
        self
    }
    /// Current authorization and size limit.
    pub const fn profile(&self) -> Profile<A> {
        self.profile
    }
    /// Current allocation, if any.
    pub const fn lease(&self) -> Option<&Lease<D>> {
        self.lease.as_ref()
    }
    /// Last accepted allocation sequence in this processor generation.
    pub const fn sequence(&self) -> Option<u32> {
        self.sequence
    }
    pub(crate) fn stale(&self) -> bool {
        self.profile.policy == Policy::Dynamic && self.sequence.is_none() && self.lease.is_some()
    }
}
pub(crate) fn layout(bytes: u32, page: usize, guard: bool) -> Option<(usize, usize)> {
    if bytes == 0 || page < 4096 || !page.is_power_of_two() {
        return None;
    }
    let grant = (bytes as usize).checked_next_multiple_of(page)?;
    let total = if guard {
        grant.checked_add(page)?
    } else {
        grant
    };
    Some((grant, total))
}
pub(crate) fn span(d: &impl DmaBuffer) -> Region {
    Region {
        base: d.bus_addr().0,
        size: d.len() as u64,
    }
}
pub(crate) fn overlaps(a: Region, b: Region) -> bool {
    a.end()
        .zip(b.end())
        .is_none_or(|(x, y)| a.base < y && b.base < x)
}
