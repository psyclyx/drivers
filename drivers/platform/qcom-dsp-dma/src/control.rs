//! Serialized domain edits, exclusive DMA loans and invalidation recovery.
use crate::{
    Error, Fault, Invalid, Mapping, Request, Result, Window,
    error::{ALIAS, PAGES, STATE, TICKET, transport},
    mapping::Plan,
};
use hw::{BusAddr, Diag, DmaBuffer, Fence, Hal, dma::Remap, error::BusError, lifecycle::enter};
use iommu::{Domain, Invalidate, inv};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// A validated, attached domain.
    Attached,
    /// Ready for new requests.
    Running,
    /// A mapping in progress, potentially awaiting TLB invalidation.
    Mapping,
    /// A mapping is being retired.
    Unmapping,
    /// All mappings and buffer reservations released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Mapping => Handoff,
        Unmapping => Handoff,
        Stopped => Stopped,
    }
}
/// Identity of one reservation in its originating slot table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    index: usize,
    generation: u64,
}
impl Ticket {
    /// Index of the reservation in the supplied slot table.
    pub const fn index(self) -> usize {
        self.index
    }
}

struct Held<'p, B> {
    buffer: B,
    plan: Plan<'p>,
    installed: usize,
    bytes: u32,
    active: bool,
}
impl<B: DmaBuffer> Held<'_, B> {
    fn stable(&self) -> bool {
        self.plan.original.addr == self.buffer.bus_addr()
            && self.plan.original.len as usize == self.buffer.len()
    }
}
/// Caller-supplied storage. Keep the table pinned while any reservation
/// remains. Reusing a released slot advances its ticket generation.
pub struct Slot<'p, B> {
    held: Option<Held<'p, B>>,
    generation: u64,
}
impl<B> Slot<'_, B> {
    /// Empty slot, suitable for `[const { Slot::EMPTY }; N]`.
    pub const EMPTY: Self = Self {
        held: None,
        generation: 0,
    };
}

/// Exclusive borrow of one active translation.
pub struct Port<'a, B> {
    buffer: &'a mut B,
    mapping: Mapping,
}
impl<'a, B: DmaBuffer> Port<'a, B> {
    /// The installed range and permissions.
    pub const fn mapping(&self) -> Mapping {
        self.mapping
    }
    fn at(self, address: BusAddr) -> Result<Remap<&'a mut B>> {
        Remap::new(self.buffer, address).map_err(|_| PAGES)
    }
    /// Lend a DMA buffer under its full firmware address.
    pub fn tagged(self) -> Result<Remap<&'a mut B>> {
        let address = self.mapping.tagged;
        self.at(address)
    }
    /// Lend a raw IOVA to a service adding its own tag.
    pub fn iova(self) -> Result<Remap<&'a mut B>> {
        let address = self.mapping.iova;
        self.at(address)
    }
}

/// A single attached translation context with a caller-selected stream
/// and aperture. Keep this owner intact through cancellation and recovery.
#[must_use]
pub struct Controller<'a, 'p, B, D: Domain, I> {
    domain: &'a mut D,
    channel: &'a mut I,
    slots: &'a mut [Slot<'p, B>],
    window: Window,
    granule: u64,
    pending: Option<Ticket>,
    flush: Option<D::Flush>,
    state: State,
}

impl<'a, 'p, B: DmaBuffer, D: Domain, I: Invalidate<D::Flush>> Controller<'a, 'p, B, D, I>
where
    D::Error: BusError,
    I::Error: BusError,
{
    /// Validate the aperture against the domain granule and address width.
    /// This does no I/O. The domain must already be attached.
    pub fn new(
        slots: &'a mut [Slot<'p, B>],
        domain: &'a mut D,
        channel: &'a mut I,
        window: Window,
    ) -> Result<Self> {
        if slots.is_empty() || slots.iter().any(|s| s.held.is_some()) {
            return Err(Invalid::Slots.into());
        }
        let granule = window.check(domain)?;
        Ok(Self {
            domain,
            channel,
            slots,
            window,
            granule,
            pending: None,
            flush: None,
            state: State::Attached,
        })
    }
    /// Current lifecycle phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The domain's current software view. TLB visibility requires a
    /// successful map or unmap completion.
    pub fn domain(&self) -> &D {
        self.domain
    }
    /// Borrow the same channel and a read-only view of its domain for
    /// interrupt service or recovery. For example, after a failed SMMU
    /// invalidation quiesce clients, stop and reinitialize the SMMU, then
    /// attach this same domain again before retrying [`Self::unmap`].
    pub fn transport(&mut self) -> (&D, &mut I) {
        (self.domain, self.channel)
    }
    /// Ticket with an unfinished domain edit.
    pub const fn pending(&self) -> Option<Ticket> {
        self.pending
    }
    /// An outstanding TLB operation pins this edit.
    pub const fn needs_invalidation(&self) -> bool {
        self.flush.is_some()
    }
    /// Reservation count, including partial and inactive mappings.
    pub fn reservations(&self) -> usize {
        self.slots.iter().filter(|s| s.held.is_some()).count()
    }
    /// Enable mapping operations after the host activates the context.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Finish after all clients have released their buffers. The caller
    /// can then detach the domain through its IOMMU driver.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running || self.reservations() != 0 {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn ready(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn held(&self, t: Ticket) -> Result<&Held<'p, B>> {
        self.slots
            .get(t.index)
            .filter(|s| s.generation == t.generation)
            .and_then(|s| s.held.as_ref())
            .ok_or(TICKET)
    }
    fn held_mut(&mut self, t: Ticket) -> Result<&mut Held<'p, B>> {
        self.slots
            .get_mut(t.index)
            .filter(|s| s.generation == t.generation)
            .and_then(|s| s.held.as_mut())
            .ok_or(TICKET)
    }
    fn prepare(&self, req: Request<'p>, buffer: &B) -> Result<(Ticket, Plan<'p>)> {
        self.ready()?;
        let plan = Plan::new(self.window, self.granule, req, buffer)?;
        if self
            .slots
            .iter()
            .filter_map(|s| s.held.as_ref())
            .any(|other| plan.aliases(&other.plan))
        {
            return Err(ALIAS);
        }
        let index = self
            .slots
            .iter()
            .position(|s| s.held.is_none() && s.generation != u64::MAX)
            .ok_or(Invalid::Slots)?;
        Ok((
            Ticket {
                index,
                generation: self.slots[index].generation + 1,
            },
            plan,
        ))
    }
    /// Reserve the host buffer and physical extents at the specified IOVA.
    /// On rejection return the unmodified allocation and error together.
    pub fn reserve(&mut self, req: Request<'p>, buffer: B) -> Result<Ticket, (Error, B)> {
        let (t, plan) = match self.prepare(req, &buffer) {
            Ok(v) => v,
            Err(e) => return Err((e, buffer)),
        };
        self.slots[t.index] = Slot {
            held: Some(Held {
                buffer,
                plan,
                installed: 0,
                bytes: 0,
                active: false,
            }),
            generation: t.generation,
        };
        Ok(t)
    }
    /// Return a reservation that was never mapped or has been fully
    /// invalidated. The ticket immediately becomes stale.
    pub fn take(&mut self, t: Ticket) -> Result<B> {
        self.ready()?;
        let held = self.held(t)?;
        if held.active || held.installed != 0 {
            return Err(STATE);
        }
        Ok(self.slots[t.index].held.take().ok_or(TICKET)?.buffer)
    }
    /// Inspect a fully installed, synchronized translation.
    pub fn mapping(&self, t: Ticket) -> Result<Mapping> {
        self.ready()?;
        let held = self.held(t)?;
        if !held.active {
            return Err(STATE);
        }
        if !held.stable() {
            return Err(PAGES);
        }
        Ok(held.plan.mapping)
    }
    /// Lend one synchronized translation to a client.
    pub fn port(&mut self, t: Ticket) -> Result<Port<'_, B>> {
        let [port] = self.ports([t])?;
        Ok(port)
    }
    /// Borrow several disjoint buffers, for example FastRPC argument
    /// storage and an SMQ slot or multiple concurrent AVS services.
    pub fn ports<const N: usize>(&mut self, tickets: [Ticket; N]) -> Result<[Port<'_, B>; N]> {
        for t in tickets {
            self.mapping(t)?;
        }
        let slots = self
            .slots
            .get_disjoint_mut(tickets.map(Ticket::index))
            .map_err(|_| ALIAS)?;
        Ok(slots.map(|s| {
            // All entries were validated above, without yielding or
            // exposing the table. Each slot is borrowed only once.
            let held = s.held.as_mut().expect("validated reservation");
            Port {
                buffer: &mut held.buffer,
                mapping: held.plan.mapping,
            }
        }))
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        enter(h, &mut self.state, State::Running);
    }
    async fn complete(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        inv::complete(h, self.domain, self.channel, &mut self.flush)
            .await
            .map_err(|e| transport(e, Fault::Invalidate))
    }
    /// Publish data, install each physical extent in order and finish
    /// its invalidation. Resume after cancellation with the same ticket
    /// once it is safe to repeat any outstanding invalidation. A failed
    /// prefix can instead be removed with [`Self::unmap`].
    pub async fn map(&mut self, h: &(impl Hal + ?Sized), t: Ticket) -> Result<Mapping> {
        let held = self.held(t)?;
        if held.active || !held.stable() {
            return Err(STATE);
        }
        let plan = held.plan;
        if self.state == State::Running {
            held.buffer.sync_for_device(0, held.buffer.len());
            h.fence(Fence::DmaWrite);
            self.pending = Some(t);
            enter(h, &mut self.state, State::Mapping);
        } else if self.state != State::Mapping || self.pending != Some(t) {
            return Err(STATE);
        }
        self.complete(h).await?;
        let map = plan.mapping;
        while let Some(&s) = plan.segments().get(self.held(t)?.installed) {
            let iova = map.iova.0 + u64::from(self.held(t)?.bytes);
            let edit = self
                .domain
                .map(h, iova, s.addr.0, u64::from(s.len), map.permissions);
            match edit {
                Ok(flush) => self.flush = flush,
                Err(error) => {
                    if self.held(t)?.installed == 0 {
                        self.reclaim(h, t)?;
                    }
                    return Err(transport(error, Fault::Map));
                }
            }
            let held = self.held_mut(t)?;
            held.installed += 1;
            held.bytes += s.len;
            self.complete(h).await?;
        }
        self.held_mut(t)?.active = true;
        self.finish(h);
        Ok(map)
    }
    fn reclaim(&mut self, h: &(impl Hal + ?Sized), t: Ticket) -> Result<()> {
        h.fence(Fence::DmaRead);
        let held = self.held_mut(t)?;
        held.buffer.sync_for_cpu(0, held.buffer.len());
        held.active = false;
        self.finish(h);
        Ok(())
    }
    /// After clients have quiesced, undo the installed prefix in reverse.
    /// Keep every page and ticket pinned on error or cancellation, then
    /// retry with the same ticket after channel recovery.
    pub async fn unmap(&mut self, h: &(impl Hal + ?Sized), t: Ticket) -> Result<()> {
        let held = self.held(t)?;
        if self.state == State::Running {
            if !held.active {
                return Err(STATE);
            }
        } else if !matches!(self.state, State::Mapping | State::Unmapping)
            || self.pending != Some(t)
        {
            return Err(STATE);
        }
        let plan = held.plan;
        self.pending = Some(t);
        if self.state != State::Unmapping {
            enter(h, &mut self.state, State::Unmapping);
        }
        self.complete(h).await?;
        while let Some(i) = self.held(t)?.installed.checked_sub(1) {
            let len = plan.segments()[i].len;
            let remain = self.held(t)?.bytes - len;
            let iova = plan.mapping.iova.0 + u64::from(remain);
            let flush = self
                .domain
                .unmap(iova, u64::from(len))
                .map_err(|e| transport(e, Fault::Unmap))?;
            self.flush = Some(flush);
            let held = self.held_mut(t)?;
            held.installed = i;
            held.bytes = remain;
            self.complete(h).await?;
        }
        self.reclaim(h, t)
    }
}
