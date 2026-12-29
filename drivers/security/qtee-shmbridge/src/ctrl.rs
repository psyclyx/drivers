//! linux: qtee_shmbridge_init, qtee_shmbridge_register,
//! qtee_shmbridge_deregister. All registration changes serialize with
//! the shared pool so no allocation can outlive the default handle.
use crate::{
    Config, Error, Fault, Invalid, Lease, Owner, Result, Slot, Unsupported,
    error::{self, SPACE, STALE, STATE},
    pool::Pool,
};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Hal, dma::View, lifecycle::enter};
use scm::{
    Reply, Request, Scm,
    bridge::{self, Access, Policy},
    memory::Region,
};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready to negotiate.
    Attached,
    /// Bridge service enabled, no default handle.
    Enabled,
    /// Default bridge and pool active.
    Running,
    /// Firmware outcome unresolved.
    Pending,
    /// All mappings released.
    Stopped,
    /// Invalid handle returned, secure reset required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Enabled => Configured,
        Running => Running,
        Pending => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Firmware registration scoped to the controller that acquired it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mapping {
    region: Region,
    handle: u64,
    serial: u64,
}
impl Mapping {
    /// Contiguous physical range.
    pub const fn region(self) -> Region {
        self.region
    }
    /// Full handle returned in a2, including zero when issued by firmware.
    pub const fn handle(self) -> u64 {
        self.handle
    }
}
/// Storage for an external mapping. The default pool has a separate entry.
#[derive(Debug, Clone, Copy)]
pub struct Entry(Option<Mapping>);
impl Entry {
    /// No active mapping.
    pub const EMPTY: Self = Self(None);
}
/// In-flight operation retained after loss of a secure reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// Enable all subsequent bridge operations.
    Enable,
    /// Add the indicated extent, including the default pool.
    Create(Region),
    /// Delete a specific live handle.
    Delete(Mapping),
}
/// Owns the bridge registry and its default communication pool.
#[must_use]
pub struct Controller<'a, D> {
    cfg: Config,
    pool: Pool<'a, D>,
    external: &'a mut [Entry],
    default: Option<Mapping>,
    serial: u64,
    enabled: bool,
    state: State,
    pending: Option<(Operation, State)>,
}
impl<'a, D: DmaBuffer> Controller<'a, D> {
    /// Check the physical pool, page geometry and empty tables without
    /// accessing their contents through DMA or calling the monitor.
    pub fn new(
        mem: D,
        slots: &'a mut [Slot],
        external: &'a mut [Entry],
        cfg: Config,
    ) -> Result<Self> {
        if external.iter().any(|e| e.0.is_some()) {
            return Err(Error::Invalid(Invalid::Active));
        }
        let pool = Pool::new(mem, slots, cfg.page)?;
        Ok(Self {
            cfg,
            pool,
            external,
            default: None,
            serial: 0,
            enabled: false,
            state: State::Attached,
            pending: None,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configured host policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// In-flight or unresolved operation.
    pub fn pending(&self) -> Option<Operation> {
        self.pending.map(|p| p.0)
    }
    /// Total dedicated physical pool, including free space.
    pub fn region(&self) -> Region {
        self.pool.region()
    }
    /// Number of outstanding page leases.
    pub const fn allocations(&self) -> usize {
        self.pool.count()
    }
    /// Last acknowledged mappings, starting with the default pool.
    /// The pending operation may have changed firmware state.
    pub fn mappings(&self) -> impl Iterator<Item = Mapping> + '_ {
        self.default
            .into_iter()
            .chain(self.external.iter().filter_map(|e| e.0))
    }
    /// Last confirmed mapping at an exact physical base address.
    pub fn query(&self, base: BusAddr) -> Option<Mapping> {
        self.mappings().find(|m| m.region.base == base.0)
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn accept(&mut self, h: &(impl Hal + ?Sized), op: Operation, reply: Reply) -> Result<State> {
        let [status, handle, _] = reply.0;
        if !matches!(op, Operation::Delete(_)) && status != 0 {
            return Err(
                if op == Operation::Enable && status == bridge::NOT_SUPPORTED {
                    Error::Unsupported(Unsupported::Bridge)
                } else {
                    Error::Device(Fault::Service(status))
                },
            );
        }
        match op {
            Operation::Enable => {
                self.enabled = true;
                Ok(State::Enabled)
            }
            Operation::Create(region) => {
                if self.mappings().any(|m| m.handle == handle) {
                    return Err(Error::Device(Fault::Handle(handle)));
                }
                // The slot and next generation were checked before submission.
                self.serial = self.serial.checked_add(1).ok_or(SPACE)?;
                let mapping = Mapping {
                    region,
                    handle,
                    serial: self.serial,
                };
                if region == self.region() {
                    self.default = Some(mapping);
                } else {
                    self.external
                        .iter_mut()
                        .find(|e| e.0.is_none())
                        .ok_or(SPACE)?
                        .0 = Some(mapping);
                }
                Ok(State::Running)
            }
            Operation::Delete(m) => {
                // The delete ABI uses only the transport return code.
                if self.default == Some(m) {
                    self.default = None;
                    self.pool.clear(h);
                    Ok(State::Stopped)
                } else {
                    self.external
                        .iter_mut()
                        .find(|e| e.0 == Some(m))
                        .ok_or(STALE)?
                        .0 = None;
                    Ok(State::Running)
                }
            }
        }
    }
    /// Resolve a lost reply from authoritative monitor evidence. Supply
    /// `Some(result)` after a successful transport continuation, or `None`
    /// only if the request was conclusively rejected before acceptance.
    /// For a completed create, [`Self::query`] returns the new handle.
    pub fn resolve(&mut self, h: &(impl Hal + ?Sized), reply: Option<Reply>) -> Result<()> {
        if self.state != State::Pending {
            return Err(STATE);
        }
        let (op, prior) = self.pending.ok_or(STATE)?;
        let Some(reply) = reply else {
            self.pending = None;
            enter(h, &mut self.state, prior);
            return Ok(());
        };
        h.fence(Fence::Full);
        match self.accept(h, op, reply) {
            Ok(next) => {
                self.pending = None;
                enter(h, &mut self.state, next);
                Ok(())
            }
            Err(e) => {
                if matches!(e, Error::Device(Fault::Service(_)) | Error::Unsupported(_)) {
                    self.pending = None;
                    enter(h, &mut self.state, prior);
                } else {
                    enter(h, &mut self.state, State::Failed);
                }
                Err(e)
            }
        }
    }
    async fn execute(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        op: Operation,
        r: Request,
    ) -> Result<()> {
        self.pending = Some((op, self.state));
        enter(h, &mut self.state, State::Pending);
        h.fence(Fence::DmaWrite);
        let reply = s.call(h, &r).await.map_err(error::transport)?;
        self.resolve(h, Some(reply))
    }
    fn create(&self, region: Region, policy: Policy<'_>) -> Result<Request> {
        if self.serial == u64::MAX {
            return Err(SPACE);
        }
        let request = policy.create(region).map_err(error::descriptor)?;
        if self.mappings().any(|m| region.intersects(m.region)) {
            return Err(Error::Invalid(Invalid::Overlap));
        }
        Ok(request)
    }
    /// Enable once and register a scrubbed default host pool. A rejected
    /// create can be retried without enabling the service again.
    pub async fn start(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Enabled | State::Stopped
        ) {
            return Err(STATE);
        }
        let region = self.region();
        let policy = match self.cfg.owner {
            Owner::Host => Policy::HOST,
            Owner::Hypervisor | Owner::Unlisted => Policy::HYPERVISOR,
        };
        let request = self.create(region, policy)?;
        if !self.enabled {
            self.execute(s, h, Operation::Enable, bridge::enable())
                .await?;
        }
        self.pool.clear(h);
        self.execute(s, h, Operation::Create(region), request).await
    }
    /// Register an authorized external mapping. Quiesce and synchronize
    /// it before calling. Keep it pinned through delete or secure reset.
    pub async fn register(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        region: Region,
        access: &[Access],
        secure: u8,
    ) -> Result<Mapping> {
        self.running()?;
        let policy = Policy {
            access,
            secure,
            hypervisor: match self.cfg.owner {
                Owner::Host => false,
                Owner::Hypervisor => true,
                Owner::Unlisted => access.is_empty(),
            },
        };
        let r = self.create(region, policy)?;
        if !self.external.iter().any(|e| e.0.is_none()) {
            return Err(SPACE);
        }
        self.execute(s, h, Operation::Create(region), r).await?;
        self.query(BusAddr(region.base)).ok_or(STALE)
    }
    /// Deregister an external mapping after its last remote use.
    pub async fn deregister(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
        m: Mapping,
    ) -> Result<()> {
        self.running()?;
        if !self.external.iter().any(|e| e.0 == Some(m)) {
            return Err(STALE);
        }
        self.execute(s, h, Operation::Delete(m), bridge::delete(m.handle))
            .await
    }
    /// Best-fit allocation rounded up to [`Config::page`], zeroed in the
    /// host and the device views before first use.
    pub fn allocate(&mut self, h: &(impl Barrier + ?Sized), bytes: usize) -> Result<Lease> {
        self.running()?;
        self.pool.allocate(h, bytes)
    }
    /// Borrow all rounded bytes as a checked DMA buffer. Clients may
    /// synchronize subranges through the returned buffer.
    pub fn view(&mut self, ticket: Lease) -> Result<View<'_, D>> {
        self.running()?;
        self.pool.view(ticket)
    }
    /// Publish all bytes of a lease before a secure client uses it.
    pub fn flush(&mut self, h: &(impl Barrier + ?Sized), ticket: Lease) -> Result<()> {
        self.view(ticket)?.sync_for_device(0, ticket.size());
        h.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Acquire secure writes after remote completion.
    pub fn invalidate(&mut self, h: &(impl Barrier + ?Sized), ticket: Lease) -> Result<()> {
        h.fence(Fence::DmaRead);
        self.view(ticket)?.sync_for_cpu(0, ticket.size());
        Ok(())
    }
    /// Scrub and release a lease after remote completion.
    pub fn free(&mut self, h: &(impl Barrier + ?Sized), ticket: Lease) -> Result<()> {
        self.running()?;
        self.pool.free(h, ticket)
    }
    /// After returning every allocation and external mapping, deregister
    /// the default pool. The service remains enabled globally.
    pub async fn stop(
        &mut self,
        s: &mut (impl Scm + ?Sized),
        h: &(impl Hal + ?Sized),
    ) -> Result<()> {
        if matches!(self.state, State::Attached | State::Enabled) {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        }
        self.running()?;
        if self.allocations() != 0 || self.external.iter().any(|e| e.0.is_some()) {
            return Err(Error::Invalid(Invalid::Active));
        }
        let m = self.default.ok_or(STATE)?;
        self.execute(s, h, Operation::Delete(m), bridge::delete(m.handle))
            .await
    }
    /// Only after the platform has reset the secure domain, revoked
    /// every mapping and drained clients. Invalidate all outstanding
    /// handles and leases, then scrub the pool.
    pub fn after_reset(&mut self, h: &(impl Hal + ?Sized)) {
        h.fence(Fence::Full);
        self.pool.clear(h);
        self.external.fill(Entry::EMPTY);
        self.default = None;
        self.pending = None;
        self.enabled = false;
        enter(h, &mut self.state, State::Stopped);
    }
    /// Reclaim the dedicated physical pool only after [`Self::stop`]
    /// or [`Self::after_reset`], or before the first call to start.
    pub fn into_buffers(self) -> D {
        self.pool.mem
    }
}
