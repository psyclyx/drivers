//! Calling convention selection, continuation and bounded busy handling.
use crate::{Error, Fault, Invalid, Result, Unsupported, Wait, wire};
use hw::{
    Barrier, Bound, Diag, DmaBuffer, Fence, Hal, error::BusError, lifecycle::enter, time::ms, wait,
};
use scm::{Mode, Reply, Request, Scm, service};
use smccc::{Monitor, Registers, Width};
/// Secure call deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum interval and total bound for busy retries.
    pub busy: Bound,
}

impl Timeouts {
    /// linux: qcom_scm_call_smccc, 21 retries after the initial attempt.
    pub const LINUX: Self = Self {
        busy: Bound::new(ms(630), ms(30)),
    };
}
/// Synchronous reentry budget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Immediate resume calls before returning an interruption.
    pub continuations: u16,
}

/// Calling convention and retry limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Fixed convention, or probe 64 then 32.
    pub width: Option<Width>,
    /// Time limits.
    pub timeouts: Timeouts,
    /// Resumption budget.
    pub retries: Retries,
}

impl Config {
    /// Negotiate the calling convention. The caller supplies a finite
    /// continuation budget for Linux's unbounded interrupted-call loop.
    pub const fn probe(continuations: u16) -> Self {
        Self {
            width: None,
            timeouts: Timeouts::LINUX,
            retries: Retries { continuations },
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No firmware calls.
    Attached,
    /// Testing register conventions.
    Probing,
    /// Accepting service requests.
    Running,
    /// Resume on the same exception context.
    Interrupted,
    /// Repeat discovery.
    Failed,
    /// No outstanding calls.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Running => Running,
        Interrupted => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// A serialized exception conduit with a private indirect-argument area.
pub struct Controller<M, D> {
    monitor: M,
    ext: D,
    cfg: Config,
    state: State,
    width: Option<Width>,
    pending: Option<(Width, Registers)>,
}
impl<M: Monitor, D: DmaBuffer> Controller<M, D> {
    /// Bind the conduit without probing it.
    pub const fn new(monitor: M, ext: D, cfg: Config) -> Self {
        Self {
            monitor,
            ext,
            cfg,
            state: State::Attached,
            width: None,
            pending: None,
        }
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Negotiated convention.
    pub const fn width(&self) -> Option<Width> {
        self.width
    }
    /// Recover the conduit and scratch buffer. Only release the latter
    /// after `stop` or an external reset that aborts all firmware work.
    pub fn into_buffers(self) -> (M, D) {
        (self.monitor, self.ext)
    }
    fn dispatch<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        width: Width,
        mut a: Registers,
    ) -> Result<Reply> {
        let resumed = self.state == State::Interrupted;
        // Each reentry completes synchronously and uses the same scratch
        // buffer. Firmware may interrupt even a fast call.
        for _ in 0..=self.cfg.retries.continuations {
            h.fence(Fence::DmaWrite);
            let out = self.monitor.invoke(a).map_err(|e| match e.bus_kind() {
                hw::Kind::Gone => Error::Gone,
                k => Error::Device(Fault::Transport(k)),
            })?;
            h.fence(Fence::DmaRead);
            if wire::status(&out, width) != wire::QCOM_SCM_INTERRUPTED {
                if self.pending.take().is_some() {
                    enter(
                        h,
                        &mut self.state,
                        if self.width.is_some() {
                            State::Running
                        } else if resumed {
                            State::Failed
                        } else {
                            State::Probing
                        },
                    );
                }
                return wire::decode(&out, width);
            }
            a = wire::continuation(a, &out);
            self.pending = Some((width, a));
            if self.state != State::Interrupted {
                enter(h, &mut self.state, State::Interrupted);
            }
        }
        Err(Error::Device(Fault::Interrupted))
    }
    /// Finish a retained continuation. If discovery was interrupted,
    /// repeat start once the probe call has returned.
    pub fn resume<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Reply> {
        let (width, a) = self.pending.ok_or(Error::Invalid(Invalid::State))?;
        self.dispatch(h, width, a)
    }
    fn probe<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Width> {
        if let Some(w) = self.cfg.width {
            return Ok(w);
        }
        let test = service::available(service::INFO_AVAILABLE).with_mode(Mode::Fast);
        // linux: __query_convention.
        for w in [Width::Smc64, Width::Smc32] {
            let a = wire::prepare(&mut self.ext, &test, w)?;
            match self.dispatch(h, w, a) {
                Ok(Reply([1, _, _])) => return Ok(w),
                Ok(_)
                | Err(
                    Error::Unsupported(Unsupported::Function) | Error::Device(Fault::Firmware(-1)),
                ) => (),
                Err(e) => return Err(e),
            }
        }
        Err(Error::Unsupported(Unsupported::Convention))
    }
    /// Query the convention or adopt a platform-provided one.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped | State::Failed) {
            return Err(Error::Invalid(Invalid::State));
        }
        let b = self.cfg.timeouts.busy;
        if b.poll.is_zero() && !b.limit.is_zero() {
            return Err(Error::Invalid(Invalid::Timing));
        }
        enter(h, &mut self.state, State::Probing);
        match self.probe(h) {
            Ok(w) => {
                self.width = Some(w);
                enter(h, &mut self.state, State::Running);
                Ok(())
            }
            Err(e) => {
                if self.pending.is_none() {
                    enter(h, &mut self.state, State::Failed);
                }
                Err(e)
            }
        }
    }
    fn prepare(&mut self, r: &Request) -> Result<(Width, Registers)> {
        let w = self
            .width
            .filter(|_| self.state == State::Running)
            .ok_or(Error::Invalid(Invalid::State))?;
        Ok((w, wire::prepare(&mut self.ext, r, w)?))
    }
    /// Synchronous attempt, with bounded continuation and no busy retry.
    #[inline]
    pub fn try_call<H: Barrier + Diag + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply> {
        let (w, a) = self.prepare(r)?;
        self.dispatch(h, w, a)
    }
    /// Standard calls wait only after an explicit busy rejection. A
    /// cancelled wait leaves no unacknowledged request in firmware.
    pub async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply> {
        if r.mode != Mode::Standard {
            return self.try_call(h, r);
        }
        let (width, registers) = self.prepare(r)?;
        let bound = self.cfg.timeouts.busy;
        let mut next = h.now();
        wait::until(h, Wait::Busy, bound, || {
            if h.now() < next {
                return None;
            }
            match self.dispatch(h, width, registers) {
                Err(Error::Device(Fault::Busy)) => {
                    next = h.now().saturating_add(bound.poll);
                    None
                }
                result => Some(result),
            }
        })
        .await?
    }
    /// Refuse to discard an interrupted request.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        self.width = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<M: Monitor, D: DmaBuffer> Scm for Controller<M, D> {
    type Error = Error;
    fn rejected_busy(&self, error: &Self::Error) -> bool {
        *error == Error::Device(Fault::Busy)
    }
    fn call<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        r: &Request,
    ) -> impl core::future::Future<Output = Result<Reply>> {
        self.call(h, r)
    }
}
