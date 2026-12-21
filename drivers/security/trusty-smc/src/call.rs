//! Standard calls, asynchronous retries and interrupt dispatch.
//! linux: trusty.c trusty_std_call_inner, trusty_std_call_helper,
//! trusty_std_call32 and nop_work_func.
use crate::{
    Config, Error, Fault, Invalid, Result, Wait,
    error::bus,
    wire::{self, Call},
};
use hw::{Fence, Hal, wait::Paced};
use smccc::Monitor;
use trusty::Request;
/// Call notifications, supplied by the CPU or scheduler integration.
/// Callbacks run synchronously and must never wait.
pub trait Events {
    /// Unmask pending secure IRQs before entering the pinned section.
    fn prepare(&mut self) {}
    /// Leave the pinned section and schedule a check for used virtqueues.
    fn returned(&mut self, _status: Result<i32>) {}
    /// Run a NOP on an available secure worker.
    fn enqueue_nop(&mut self) {}
    /// Has another CPU completed a NOP since entry? Return `None` to use
    /// the full configured idle delay.
    fn idle_complete(&mut self) -> Option<bool> {
        None
    }
}
impl Events for () {}
/// A synchronous call can require a later attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// The service has returned, including normal negative replies.
    Complete(i32),
    /// Re-enter with the same request after a backoff.
    Busy,
    /// Another CPU should enter Trusty before retrying.
    Idle,
}
#[derive(Clone, Copy)]
struct Pending {
    request: Request,
    original: Call,
    next: Call,
}
/// A pinned CPU context and any outstanding service continuation.
pub(crate) struct Lane<M> {
    pub(crate) monitor: M,
    pub(crate) api: u32,
    pub(crate) cfg: Config,
    pending: Option<Pending>,
    pub(crate) crashed: bool,
    pub(crate) nop: bool,
}
impl<M: Monitor> Lane<M> {
    pub(crate) const fn new(monitor: M, cfg: Config, api: u32) -> Self {
        Self {
            monitor,
            cfg,
            api,
            pending: None,
            crashed: false,
            nop: false,
        }
    }
    pub(crate) fn fast(&mut self, nr: u16, args: [u32; 3]) -> Result<i32> {
        Ok(self
            .monitor
            .invoke(Call::fast(nr, args).frame())
            .map_err(bus)?[0] as i32)
    }
    pub(crate) fn pending(&self) -> Option<Request> {
        self.pending.map(|p| p.request)
    }
    // FIQ restarts and the first BUSY retries stay in a single pinned
    // interval. A returned FIQ_BUSY retries the interrupted call itself.
    fn inner(&mut self, h: &(impl hw::Barrier + ?Sized), p: &mut Pending) -> Result<i32> {
        let mut retries = self.cfg.retries.busy;
        let mut fiqs = self.cfg.retries.fiq;
        loop {
            h.fence(Fence::DmaWrite);
            let r = self.monitor.invoke(p.next.frame()).map_err(bus)?;
            h.fence(Fence::DmaRead);
            let status = r[0] as i32;
            match status {
                wire::FIQ_INTERRUPTED => {
                    p.next = Call::RESTART_FIQ;
                    self.pending = Some(*p);
                    if fiqs == 0 {
                        return Err(Error::Device(Fault::Interrupted));
                    }
                    fiqs -= 1;
                }
                wire::BUSY => {
                    p.next = p.original;
                    if self.pending.is_some() {
                        self.pending = Some(*p);
                    }
                    if retries == 0 {
                        return Ok(status);
                    }
                    retries -= 1;
                }
                _ => return Ok(status),
            }
        }
    }
    pub(crate) fn step(
        &mut self,
        h: &(impl hw::Barrier + ?Sized),
        events: &mut impl Events,
        r: Request,
    ) -> Result<Progress> {
        if self.crashed {
            return Err(Error::Device(Fault::Crashed));
        }
        let initial = Call::request(self.api, r);
        let mut p = self.pending.unwrap_or(Pending {
            request: r,
            original: initial,
            next: initial,
        });
        if p.request != r {
            return Err(Error::Invalid(Invalid::Retry));
        }
        for _ in 0..=self.cfg.retries.restarts {
            events.prepare();
            let result = self.inner(h, &mut p);
            events.returned(result);
            let status = result?;
            let restart = match status {
                wire::PANIC => {
                    self.crashed = true;
                    return Err(Error::Device(Fault::Crashed));
                }
                wire::BUSY => return Ok(Progress::Busy),
                wire::CPU_IDLE | wire::INTERRUPTED => Call::RESTART_LAST,
                wire::NOP_INTERRUPTED if initial.concurrent() => Call::NOP,
                other => {
                    self.pending = None;
                    return Ok(Progress::Complete(
                        if other == wire::NOP_DONE && initial.concurrent() {
                            0
                        } else {
                            other
                        },
                    ));
                }
            };
            p.original = restart;
            p.next = restart;
            self.pending = Some(p);
            if status == wire::CPU_IDLE {
                return Ok(Progress::Idle);
            }
            if status == wire::INTERRUPTED {
                self.nop = true;
                events.enqueue_nop();
            }
        }
        Err(Error::Device(Fault::Interrupted))
    }
    pub(crate) async fn call<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        events: &mut impl Events,
        r: Request,
    ) -> Result<i32> {
        let t = self.cfg.timeouts;
        let mut pace = Paced::start(h, Wait::Service, t.service.backoff(t.max_backoff));
        loop {
            match self.step(h, events, r) {
                Ok(Progress::Complete(x)) => return pace.ready(Ok(x)),
                Ok(Progress::Busy) => pace.not_yet(wire::BUSY.cast_unsigned()).await?,
                Ok(Progress::Idle) => {
                    let until = h.now().saturating_add(t.idle.limit);
                    // linux: trusty_std_call_cpu_idle resumes even after a missed
                    // completion. The outer bound still caps repeated idle replies.
                    loop {
                        let now = h.now();
                        let remaining = until.since(now);
                        let delay = match events.idle_complete() {
                            Some(true) => t.service.poll,
                            Some(false) => t.idle.poll.min(remaining),
                            None => remaining,
                        };
                        pace.not_yet_in(delay.max(t.service.poll), wire::CPU_IDLE.cast_unsigned())
                            .await?;
                        if h.now() >= until || events.idle_complete() == Some(true) {
                            break;
                        }
                    }
                }
                Err(e) => return pace.ready(Err(e)),
            }
        }
    }
}
/// Independent per-CPU NOP worker for API 2 and later. Shut down workers
/// before the owning controller unmaps its pages.
pub struct Worker<M>(pub(crate) Lane<M>);
impl<M: Monitor> Worker<M> {
    /// Run a NOP or a non-blocking virtqueue kick. On an interrupted
    /// operation, supply the same notification to resume.
    pub async fn run<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        events: &mut impl Events,
        kick: Option<(u32, u32)>,
    ) -> Result<i32> {
        let r = match kick {
            None => Request::NOP,
            Some((dev, ring)) if self.0.api >= 3 => Request::kick(dev, ring),
            Some(_) => return Err(Error::Unsupported(crate::Unsupported::Nop)),
        };
        self.0.call(h, events, r).await
    }
    /// In-progress NOP request.
    pub fn pending(&self) -> Option<Request> {
        self.0.pending()
    }
    /// Return the private CPU conduit.
    pub fn into_monitor(self) -> M {
        self.0.monitor
    }
}
/// Trusted interrupt classes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum IrqKind {
    /// Shared interrupt line.
    Normal,
    /// Banked CPU-local interrupt.
    PerCpu,
    /// Direct notification, no masking.
    Doorbell,
}

/// Trusted interrupt assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IrqHandle {
    /// Firmware interrupt number.
    pub number: u32,
    /// Routing class.
    pub kind: IrqKind,
}

/// Interrupt work item.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Source assignment.
    pub line: IrqHandle,
    /// Hold this line masked until the next monitor entry.
    pub mask: bool,
}

impl IrqHandle {
    /// Capture in the host IRQ handler. The interrupt controller owns the
    /// physical EOI and line mask. linux: trusty_irq_handler.
    #[inline]
    pub const fn take_irq(self) -> Irq {
        Irq {
            line: self,
            mask: !matches!(self.kind, IrqKind::Doorbell),
        }
    }
}
