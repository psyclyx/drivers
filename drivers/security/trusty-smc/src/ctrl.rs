//! Version and feature discovery, per-CPU calls and memory ownership.
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    call::{Events, Irq, IrqHandle, IrqKind, Lane, Progress, Worker},
    ffa::{self, Endpoints},
};
use core::time::Duration;
use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Hal, Segment, lifecycle::enter, time::ms};
use smccc::Monitor;
use trusty::{Id, Request, Transfer, Trusty};
/// Standard-call time limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Overall deadline and initial busy delay.
    pub service: Bound,
    /// Maximum busy delay.
    pub max_backoff: Duration,
    /// Maximum delay for a NOP on another CPU and completion check interval.
    pub idle: Bound,
}

impl Timeouts {
    /// linux: trusty_std_call_helper and trusty_std_call_cpu_idle.
    /// Linux retries indefinitely. This port adds a finite outer bound.
    pub const LINUX: Self = Self {
        service: Bound::new(ms(30_000), ms(1)),
        max_backoff: ms(1024),
        idle: Bound::new(ms(10_000), ms(10)),
    };
    fn valid(self) -> bool {
        !self.service.poll.is_zero()
            && self.max_backoff >= self.service.poll
            && !self.idle.poll.is_zero()
    }
}
/// Immediate re-entry budgets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Additional attempts while the call is rejected as busy.
    pub busy: u8,
    /// Same-CPU FIQ resumptions per pinned interval.
    pub fiq: u16,
    /// Standard call or NOP resumptions before yielding to the owner.
    pub restarts: u16,
}

impl Retries {
    /// linux: trusty_std_call_inner makes five busy retries. Bound the
    /// interrupted loops which Linux permits to continue indefinitely.
    pub const LINUX: Self = Self {
        busy: 5,
        fiq: 64,
        restarts: 64,
    };
}
/// Firmware endpoint and control limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Remote FF-A endpoint.
    pub receiver: u16,
    /// Translation table memory indices by [`trusty::Cache`] variant.
    pub legacy_indices: [u8; 5],
    /// Set the legacy page descriptor nG bit.
    pub legacy_ng: bool,
    /// Backoff and idle limits.
    pub timeouts: Timeouts,
    /// Immediate retry limits.
    pub retries: Retries,
}

impl Config {
    /// linux: trusty_init_mem_object. The legacy page table indices follow
    /// arm64 memory.h. Override them to reflect the host MAIR layout.
    pub const LINUX: Self = Self {
        receiver: 0x8000,
        legacy_indices: [3, 4, 2, 0, 0],
        legacy_ng: false,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
    };
    /// Legacy ns_mem_page_info. linux: trusty_encode_page_info.
    pub const fn legacy(self, s: Segment, x: Transfer) -> Result<Id> {
        if !ffa::valid(s) {
            return Err(Error::Invalid(Invalid::Region));
        }
        if s.end() > (1u64 << 48) || x.lend || x.tag != 0 {
            return Err(Error::Unsupported(Unsupported::Memory));
        }
        let idx = self.legacy_indices[x.cache as usize];
        if idx > 7 {
            return Err(Error::Invalid(Invalid::Attributes));
        }
        let attr = (x.cache.attributes().0 as u64) << 48;
        let pte = 3
            | ((idx as u64) << 2)
            | ((x.read_only as u64) << 7)
            | ((x.inner as u64) * 0x300)
            | (1 << 10)
            | ((self.legacy_ng as u64) << 11);
        Ok(Id(s.addr.0 | pte | attr))
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Unprobed conduit.
    Attached,
    /// Version negotiation.
    Probing,
    /// Accepting service requests.
    Running,
    /// CPU suspended.
    Suspended,
    /// Firmware unavailable.
    Failed,
    /// No mapped memory.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Running => Running,
        Suspended => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// A serialized Trusty conduit with its own pair of FF-A mailboxes.
/// `N` bounds live grants, including the log, scheduler and virtqueues.
pub struct Controller<M, D, const N: usize> {
    lane: Lane<M>,
    state: State,
    tx: D,
    rx: D,
    endpoints: Option<Endpoints>,
    grants: [Option<Id>; N],
    uncertain: bool,
}
impl<M: Monitor, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Attach without invoking firmware.
    pub const fn new(monitor: M, tx: D, rx: D, cfg: Config) -> Self {
        Self {
            lane: Lane::new(monitor, cfg, 0),
            state: State::Attached,
            tx,
            rx,
            endpoints: None,
            grants: [None; N],
            uncertain: false,
        }
    }
    /// Return mailboxes and the conduit. Release buffers only after stop
    /// or an external reset establishing that Trusty lost all mappings.
    pub fn into_buffers(self) -> (M, D, D) {
        (self.lane.monitor, self.tx, self.rx)
    }
    /// Lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Negotiated sender and receiver when FF-A is in use.
    pub const fn endpoints(&self) -> Option<Endpoints> {
        self.endpoints
    }
    /// True when a malformed transfer reply has left ownership unresolved.
    /// Keep affected pages pinned until a platform reset.
    pub const fn uncertain(&self) -> bool {
        self.uncertain
    }
    /// The pending service, if an accepted request needs resumption.
    pub fn pending(&self) -> Option<Request> {
        self.lane.pending()
    }
    /// Consume accumulated NOP work (coalesced across notifications).
    pub fn take_nop(&mut self) -> bool {
        core::mem::take(&mut self.lane.nop)
    }
    /// Queue work from a trusted IRQ. Restore masked lines in
    /// [`Events::prepare`] before the next monitor transition.
    #[inline]
    pub fn on_irq(&mut self, _irq: Irq) {
        self.lane.nop = true;
    }
    fn running(&self) -> Result<()> {
        if self.uncertain {
            return Err(Error::Device(Fault::Ownership));
        }
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    fn free(&self) -> Result<()> {
        self.running()?;
        if self.pending().is_some() {
            return Err(Error::Invalid(Invalid::Retry));
        }
        Ok(())
    }
    fn probe(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        // linux: trusty_init_api_version. Unknown discovery predates version 1.
        let v = self.lane.fast(11, [trusty::CURRENT, 0, 0])?.cast_unsigned();
        let api = if v == u32::MAX { 0 } else { v };
        if api > trusty::CURRENT {
            return Err(Error::Unsupported(Unsupported::Api(api)));
        }
        if api >= 5 {
            self.endpoints = Some(ffa::init(
                &mut self.lane.monitor,
                h,
                &mut self.tx,
                &mut self.rx,
                self.lane.cfg.receiver,
            )?);
        }
        self.lane.api = api;
        Ok(())
    }
    /// Discover Trusty and optionally map the FF-A pages.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Failed | State::Stopped)
            || self.lane.crashed
            || self.uncertain
        {
            return Err(Error::Invalid(Invalid::State));
        }
        if !self.lane.cfg.timeouts.valid() {
            return Err(Error::Invalid(Invalid::Time));
        }
        enter(h, &mut self.state, State::Probing);
        let result = self.probe(h);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Obtain an independent NOP lane with the negotiated API.
    pub fn worker<T: Monitor>(&self, monitor: T) -> Result<Worker<T>> {
        self.running()?;
        if self.lane.api < 2 {
            return Err(Error::Unsupported(Unsupported::Nop));
        }
        Ok(Worker(Lane::new(monitor, self.lane.cfg, self.lane.api)))
    }
    /// Next IRQ of this class at or after `min`. linux: trusty_smc_get_next_irq.
    pub fn next_irq(&mut self, kind: IrqKind, min: u32) -> Result<Option<IrqHandle>> {
        self.running()?;
        let n = self.lane.fast(3, [min, kind as u32, 0])?;
        if n < 0 {
            return Ok(None);
        }
        if (n.cast_unsigned()) < min {
            return Err(Error::Device(Fault::Protocol));
        }
        Ok(Some(IrqHandle {
            kind,
            number: n.cast_unsigned(),
        }))
    }
    /// Read a version or panic string, without the trailing NUL.
    /// linux: trusty_get_string.
    pub fn message(&mut self, panic: bool, out: &mut [u8]) -> Result<usize> {
        if !(panic && self.lane.crashed) {
            self.running()?;
        }
        let nr = if panic { 14 } else { 10 };
        let n = self.lane.fast(nr, [u32::MAX, 0, 0])?;
        let len = usize::try_from(n).map_err(|_| Error::Device(Fault::Service(n)))?;
        if len > 128 {
            return Err(Error::Device(Fault::Protocol));
        }
        if out.len() < len {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        for (i, b) in out[..len].iter_mut().enumerate() {
            let a = self.lane.fast(nr, [i as u32, 0, 0])?;
            *b = u8::try_from(a).map_err(|_| Error::Device(Fault::Protocol))?;
        }
        Ok(len)
    }
    /// Notify firmware before a CPU goes offline.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.free()?;
        let status = self.lane.fast(7, [0; 3])?;
        if status != 0 {
            return Err(Error::Device(Fault::Service(status)));
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Notify firmware on return to that CPU.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Error::Invalid(Invalid::State));
        }
        let status = self.lane.fast(8, [0; 3])?;
        if status != 0 {
            return Err(Error::Device(Fault::Service(status)));
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Try one synchronous batch. Busy and idle indicate a need to reschedule.
    #[inline]
    pub fn try_call<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        events: &mut impl Events,
        r: Request,
    ) -> Result<Progress> {
        self.running()?;
        let result = self.lane.step(h, events, r);
        if self.lane.crashed {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Invoke a standard service with preemption and NOP callbacks.
    pub async fn call_with<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        events: &mut impl Events,
        r: Request,
    ) -> Result<i32> {
        self.running()?;
        let result = self.lane.call(h, events, r).await;
        if self.lane.crashed {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Caller has stopped NOP workers and reclaimed all shared memory.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.free()?;
        if self.grants.iter().any(Option::is_some) {
            return Err(Error::Invalid(Invalid::Handle));
        }
        if self.endpoints.is_some() {
            ffa::unmap(&mut self.lane.monitor, h, &self.rx)?;
            self.endpoints = None;
        }
        self.lane.nop = false;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<M: Monitor, D: DmaBuffer, const N: usize> Trusty for Controller<M, D, N> {
    type Error = Error;
    fn api(&self) -> u32 {
        self.lane.api
    }
    fn share<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        segments: &[Segment],
        transfer: Transfer,
    ) -> Result<Id> {
        self.free()?;
        let slot = self
            .grants
            .iter()
            .position(Option::is_none)
            .ok_or(Error::Invalid(Invalid::Capacity))?;
        let id = if let Some(ids) = self.endpoints {
            match ffa::share(
                &mut self.lane.monitor,
                h,
                &mut self.tx,
                &self.rx,
                ids,
                segments,
                transfer,
            ) {
                Ok(id) if self.grants.contains(&Some(id)) => {
                    self.uncertain = true;
                    return Err(Error::Device(Fault::Ownership));
                }
                Err(e @ (Error::Gone | Error::Device(Fault::Bus(_) | Fault::Ownership))) => {
                    self.uncertain = true;
                    return Err(e);
                }
                result => result?,
            }
        } else {
            let [s] = segments else {
                return Err(Error::Unsupported(Unsupported::Memory));
            };
            let id = self.lane.cfg.legacy(*s, transfer)?;
            if self.grants.contains(&Some(id)) {
                return Err(Error::Invalid(Invalid::Handle));
            }
            h.fence(Fence::DmaWrite);
            id
        };
        self.grants[slot] = Some(id);
        Ok(id)
    }
    fn grant_uncertain(&self) -> bool {
        self.uncertain()
    }
    fn reclaim<H: Barrier + ?Sized>(&mut self, h: &H, id: Id) -> Result<()> {
        self.free()?;
        let slot = self
            .grants
            .iter_mut()
            .find(|g| **g == Some(id))
            .ok_or(Error::Invalid(Invalid::Handle))?;
        if self.endpoints.is_some() {
            ffa::reclaim(&mut self.lane.monitor, h, id)?;
        } else {
            h.fence(Fence::DmaRead);
        }
        *slot = None;
        Ok(())
    }
    fn pending(&self) -> Option<Request> {
        Self::pending(self)
    }
    fn try_notify<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: u32,
        ring: u32,
    ) -> Result<Option<i32>> {
        Ok(
            match self.try_call(h, &mut (), Request::kick(device, ring))? {
                Progress::Complete(status) => Some(status),
                Progress::Idle | Progress::Busy => None,
            },
        )
    }
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: Request) -> Result<i32> {
        self.call_with(h, &mut (), r).await
    }
}
