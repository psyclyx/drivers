//! Reservation lifetime and exclusive SCM grants.
//!
//! linux: msm_memshare.c shared_hyp_mapping, memshare_child_probe,
//! modem_notifier_cb and handle_free_generic_req.
use crate::{
    Block, Client, Config, Error, Fault, Lease, Owner, Policy, Pool, Processor, Result, State,
    Uncertain,
    error::{self, INDEX, MEMORY, POOL, PROFILE, RANGE, RESOLUTION, SCRATCH, STATE},
    heap::{layout, overlaps, span},
    server::Exchange,
};
use hw::{DmaBuffer, Fence, Hal, lifecycle::enter};
use qmi::memshare as wire;
use scm::{
    Scm,
    memory::{self, Grant, HLOS, RW, RWX, Region},
};
/// Service state and the pending request or reply. Keep all referenced
/// storage resident until [`Self::stop`] succeeds.
#[must_use]
pub struct Controller<'a, A, D> {
    pub(crate) state: State,
    pub(crate) cfg: Config,
    pub(crate) clients: &'a mut [Client<A, D>],
    scratch: &'a mut D,
    uncertain: Option<Uncertain>,
    pub(crate) restarting: u8,
    pub(crate) boot: ipc::Binding,
    pub(crate) retired: bool,
    pub(crate) pending: Option<Exchange<A>>,
    pub(crate) reply: [u8; wire::SINGLE_RESPONSE],
}
pub(crate) const fn vm(vmid: u8) -> bool {
    vmid < 64 && vmid != HLOS
}
fn mark(processor: Processor) -> u8 {
    1 << processor as u32
}
impl<'a, A: Copy + Eq, D: DmaBuffer> Controller<'a, A, D> {
    /// Validate an empty client table and physical assignment scratch.
    /// Client keys must be globally unique within this service.
    pub fn new(clients: &'a mut [Client<A, D>], scratch: &'a mut D, cfg: Config) -> Result<Self> {
        if clients.is_empty() || layout(1, cfg.page, false).is_none() {
            return Err(PROFILE);
        }
        if scratch.len() < crate::SCRATCH
            || !scratch.bus_addr().is_aligned(64)
            || span(scratch).end().is_none()
        {
            return Err(SCRATCH);
        }
        for (i, c) in clients.iter().enumerate() {
            let p = c.profile;
            if !vm(p.vmid)
                || p.key.client == 1000
                || c.lease.is_some()
                || clients[..i].iter().any(|v| v.profile.key == p.key)
            {
                return Err(PROFILE);
            }
            if p.maximum != 0 && layout(p.maximum, cfg.page, p.guard).is_none() {
                return Err(RANGE);
            }
        }
        Ok(Self {
            state: State::Attached,
            cfg,
            clients,
            scratch,
            uncertain: None,
            restarting: 0,
            boot: ipc::Binding::new(),
            retired: false,
            pending: None,
            reply: [0; wire::SINGLE_RESPONSE],
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Inspect one client's confirmed allocation and authorization.
    pub fn client(&self, index: usize) -> Option<&Client<A, D>> {
        self.clients.get(index)
    }
    /// Memory of a [shared](Client::shared) client while the remote VM has
    /// it too. The peer writes at any time, so treat the contents as
    /// hostile. linux: qcom_glink_mem_entry_init
    pub fn shared(&self, index: usize) -> Option<&D> {
        let c = self.clients.get(index)?;
        let lease = c.lease.as_ref()?;
        (c.shared && lease.owner == Owner::Remote).then_some(&lease.buffer)
    }
    /// Offer another size than the maximum, and hand out exactly this much
    /// for any request. `None` returns to the maximum. An existing
    /// allocation keeps its size. linux: dynamic_size_store
    pub fn offer(&mut self, index: usize, bytes: Option<u32>) -> Result<()> {
        let c = self.clients.get_mut(index).ok_or(INDEX)?;
        if bytes.is_some_and(|n| n == 0 || n > c.profile.maximum) {
            return Err(RANGE);
        }
        c.offer = bytes;
        Ok(())
    }
    /// Last ownership transition that failed without a reliable reply.
    pub const fn uncertain(&self) -> Option<Uncertain> {
        self.uncertain
    }
    /// Record an externally verified owner after transport recovery.
    /// Never infer the owner solely from a timeout. Resume the interrupted
    /// startup, service, restart or shutdown operation afterwards.
    pub fn resolve(
        &mut self,
        h: &(impl Hal + ?Sized),
        change: Uncertain,
        confirmed: Owner,
    ) -> Result<()> {
        if self.state != State::Failed || self.uncertain != Some(change) {
            return Err(RESOLUTION);
        }
        let lease = self.clients[change.index]
            .lease
            .as_mut()
            .ok_or(RESOLUTION)?;
        h.fence(Fence::Full);
        lease.owner = confirmed;
        self.uncertain = None;
        enter(h, &mut self.state, change.phase);
        Ok(())
    }
    fn valid(&self, buffer: &D, total: usize) -> bool {
        let extent = span(buffer);
        buffer.len() >= total
            && buffer.bus_addr().is_aligned(self.cfg.page as u64)
            && !overlaps(extent, span(self.scratch))
            && !self
                .clients
                .iter()
                .filter_map(|c| c.lease.as_ref())
                .any(|v| overlaps(extent, span(&v.buffer)))
    }
    fn allocate(
        &mut self,
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        index: usize,
        bytes: u32,
    ) -> Result<()> {
        if self.clients[index].lease.is_some() {
            return Ok(());
        }
        let Client {
            profile: p, offer, ..
        } = self.clients[index];
        let visible = offer.unwrap_or(bytes.min(p.maximum));
        if visible == 0 {
            return Err(MEMORY);
        }
        let (size, total) = layout(visible, self.cfg.page, p.guard).ok_or(RANGE)?;
        let buffer = pool.take(p.key, total, self.cfg.page).ok_or(MEMORY)?;
        if !self.valid(&buffer, total) {
            pool.put(p.key, buffer);
            return Err(POOL);
        }
        let address = buffer.bus_addr().0;
        self.clients[index].lease = Some(Lease {
            buffer,
            block: Block {
                address,
                bytes: visible,
            },
            region: Region {
                base: address,
                size: size as u64,
            },
            owner: Owner::Host,
        });
        Ok(())
    }
    async fn assign(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        index: usize,
        target: Owner,
    ) -> Result<()> {
        let c = &mut self.clients[index];
        let lease = c.lease.as_mut().ok_or(STATE)?;
        if lease.owner == target {
            return Ok(());
        }
        let host = Grant {
            vmid: HLOS,
            permissions: RW,
        };
        let remote = Grant {
            vmid: c.profile.vmid,
            permissions: RW,
        };
        let shared = [host, remote];
        let own = [Grant {
            permissions: RWX,
            ..host
        }];
        let (mut owners, grants) = match target {
            Owner::Remote => {
                let size = lease.region.size as usize;
                lease.buffer.zero(0, size);
                lease.buffer.sync_for_device(0, size);
                h.fence(Fence::DmaWrite);
                (
                    1u64 << HLOS,
                    if c.shared { &shared[..] } else { &shared[1..] },
                )
            }
            Owner::Host => (
                1u64 << c.profile.vmid | u64::from(c.shared) << HLOS,
                &own[..],
            ),
        };
        match memory::assign(s, h, self.scratch, &[lease.region], &mut owners, grants).await {
            Ok(()) => {
                lease.owner = target;
                Ok(())
            }
            Err(scm::Error::Device(scm::Fault::Service(code))) => {
                Err(Error::Device(Fault::Service(code)))
            }
            Err(scm::Error::Invalid(_)) => Err(SCRATCH),
            Err(e) => {
                self.uncertain = Some(Uncertain {
                    index,
                    target,
                    phase: self.state,
                });
                enter(h, &mut self.state, State::Failed);
                Err(error::monitor(e))
            }
        }
    }
    pub(crate) async fn grant(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
        index: usize,
        bytes: u32,
    ) -> Result<Block> {
        self.allocate(pool, index, bytes)?;
        let result = self.assign(s, h, index, Owner::Remote).await;
        if matches!(result, Err(Error::Device(Fault::Service(_)))) {
            self.recycle(pool, h, index)?;
        }
        result?;
        Ok(self.clients[index].lease.as_ref().ok_or(STATE)?.block)
    }
    fn recycle(
        &mut self,
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
        index: usize,
    ) -> Result<()> {
        let c = &mut self.clients[index];
        if !c.lease.as_ref().is_some_and(|v| v.owner == Owner::Host) {
            return Err(STATE);
        }
        let mut lease = c.lease.take().ok_or(STATE)?;
        let size = lease.region.size as usize;
        h.fence(Fence::DmaRead);
        lease.buffer.sync_for_cpu(0, size);
        lease.buffer.zero(0, size);
        lease.buffer.sync_for_device(0, size);
        h.fence(Fence::DmaWrite);
        pool.put(c.profile.key, lease.buffer);
        c.sequence = None;
        Ok(())
    }
    pub(crate) async fn reclaim(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
        index: usize,
    ) -> Result<()> {
        if self.clients[index].lease.is_none() {
            return Ok(());
        }
        self.assign(s, h, index, Owner::Host).await?;
        self.recycle(pool, h, index)
    }
    /// Prepare all enabled boot reservations. If memory is temporarily
    /// unavailable, repeat this call or stop to undo prior reservations.
    pub async fn start(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Preparing | State::Stopped
        ) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Preparing);
        for i in 0..self.clients.len() {
            let p = self.clients[i].profile;
            if p.policy == Policy::Boot && p.maximum != 0 {
                self.grant(s, pool, h, i, p.maximum).await?;
            }
        }
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Mark allocations unused at the start of a remote restart.
    /// The host must fence off pending requests from the old generation.
    pub fn before_shutdown(&mut self, processor: Processor) -> Result<()> {
        if self.state != State::Online
            || self.pending.is_some()
            || self.restarting & mark(processor) != 0
        {
            return Err(STATE);
        }
        for c in self
            .clients
            .iter_mut()
            .filter(|v| v.profile.key.processor == processor)
        {
            c.sequence = None;
        }
        self.restarting |= mark(processor);
        // All processors using this socket have been fenced. They may
        // request retained allocations over a newly negotiated edge.
        if self
            .clients
            .iter()
            .all(|c| self.restarting & mark(c.profile.key.processor) != 0)
        {
            self.boot.reset();
            self.retired = false;
            self.reply.fill(0);
        }
        Ok(())
    }
    /// Change a trusted endpoint during a processor restart, before
    /// accepting any request for this client in the new generation.
    pub fn rebind(&mut self, index: usize, peer: A) -> Result<()> {
        let c = self.clients.get_mut(index).ok_or(INDEX)?;
        if self.state != State::Online
            || self.pending.is_some()
            || self.restarting & mark(c.profile.key.processor) == 0
            || c.sequence.is_some()
        {
            return Err(STATE);
        }
        c.profile.peer = peer;
        Ok(())
    }
    /// Reclaim unused dynamic allocations after the new firmware has
    /// requested the leases it will keep. The remote must have stopped
    /// accessing all unrequested regions. Retained buffers stay assigned.
    pub async fn after_powerup(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
        processor: Processor,
    ) -> Result<()> {
        if self.state != State::Online
            || self.retired
            || self.pending.is_some()
            || self.restarting & mark(processor) == 0
        {
            return Err(STATE);
        }
        for i in 0..self.clients.len() {
            let c = &self.clients[i];
            if c.profile.key.processor == processor && c.stale() {
                self.reclaim(s, pool, h, i).await?;
            }
        }
        self.restarting &= !mark(processor);
        Ok(())
    }
    /// Stop listening and reclaim every region, including permanent
    /// reservations. Require remote DMA quiescence. A failed handback
    /// retains the memory and allows resuming this call.
    pub async fn stop(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        pool: &mut (impl Pool<Buffer = D> + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Online | State::Preparing | State::Stopping
        ) || self.pending.is_some()
        {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Stopping);
        for index in (0..self.clients.len()).rev() {
            self.reclaim(s, pool, h, index).await?;
        }
        self.boot.reset();
        self.retired = false;
        self.reply.fill(0);
        self.restarting = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    pub(crate) fn check_online(&self) -> Result<()> {
        if self.state == State::Online {
            Ok(())
        } else {
            Err(STATE)
        }
    }
}
