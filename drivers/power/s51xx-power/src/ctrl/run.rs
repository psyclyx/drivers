//! Execute one finite plan. All external awaits leave a recoverable
//! cursor in the controller.
use super::{
    Controller, Operation, Request, State,
    sequence::{Plan, Step},
    timing::Delay,
};
use crate::{Error, Fault, Invalid, Result, Signal, Wait, error::adapter};
use gpio::Gpio;
use hw::{Clock, Diag, Kind, Sleep, error::BusError, lifecycle::enter, wait};

impl<P: Copy + Eq> Controller<P> {
    /// Power on with a cold GPIO cycle. The host has already prepared
    /// shared control state and disabled sideband interrupts.
    pub async fn start<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        g: &mut G,
        provider: &mut impl AsyncFnMut(Request) -> Result<(), Kind>,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.apply(h, g, provider, Operation::Start).await
    }
    /// Start and drive a sequence. [`Operation::Sleep`] requires
    /// [`Self::idle`] so the pending-traffic check cannot be skipped.
    /// Resume an interrupted operation with [`Self::resume`].
    pub async fn apply<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        g: &mut G,
        provider: &mut impl AsyncFnMut(Request) -> Result<(), Kind>,
        operation: Operation,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if operation == Operation::Sleep {
            return Err(Invalid::State.into());
        }
        if operation == Operation::Stop {
            return self.stop(h, g, provider).await;
        }
        if self.next.is_some() {
            return Err(Invalid::Busy.into());
        }
        let plan = self.plan(operation)?;
        if operation == Operation::Suspend {
            self.check_active(h, g)?;
            self.refresh(g)?;
            if self.blocks_suspend() {
                return Err(Invalid::Busy.into());
            }
        }
        self.begin(h, plan);
        self.resume(h, g, provider).await
    }
    /// Drain traffic and attempt runtime suspend. With the sender
    /// gate held, check shared queues and reserved notifications in
    /// `pending`. A new peer wake or pending bytes keep the link up.
    pub async fn idle<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        g: &mut G,
        provider: &mut impl AsyncFnMut(Request) -> Result<(), Kind>,
        pending: impl FnOnce() -> bool,
    ) -> Result<bool>
    where
        G::Error: BusError,
    {
        if self.state != State::Online || self.runtime.suspended {
            return Err(Invalid::State.into());
        }
        wait::delay(h, self.cfg.timeouts.drain).await;
        self.check_active(h, g)?;
        self.refresh_wake(g)?;
        if self.runtime.peer_wake || pending() {
            return Ok(false);
        }
        let plan = self.plan(Operation::Sleep)?;
        self.begin(h, plan);
        self.resume(h, g, provider).await?;
        Ok(true)
    }
    /// Stop even an interrupted sequence, respecting the remaining
    /// hold time and releasing only committed resources. Resolve
    /// pending provider operations first. Mask host interrupts before
    /// this call and quiesce DMA while the link is still accessible.
    pub async fn stop<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        g: &mut G,
        provider: &mut impl AsyncFnMut(Request) -> Result<(), Kind>,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.pending().is_some() {
            return Err(Invalid::Pending.into());
        }
        if self.state == State::Stopped {
            return Ok(());
        }
        if self.operation() != Some(Operation::Stop) {
            let plan = self.plan(Operation::Stop)?;
            self.begin(h, plan);
        }
        self.resume(h, g, provider).await
    }
    fn begin(&mut self, h: &(impl Diag + ?Sized), plan: Plan) {
        self.next = Some(plan);
        self.runtime.invalidate();
        enter(h, &mut self.state, State::Transition);
    }
    fn progress(&mut self) -> Result<&mut Plan> {
        self.next.as_mut().ok_or_else(|| Invalid::State.into())
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let done = self.next.take().ok_or(Invalid::State)?;
        self.runtime.finish(done.operation);
        self.partial = matches!(done.operation, Operation::Reset(super::Reset::Partial));
        self.lost = false;
        enter(h, &mut self.state, done.target);
        Ok(())
    }
    /// Finish the operation in [`Self::operation`]. A rejected
    /// provider request is retried. A *cancelled* callback needs
    /// [`Self::resolve`]. Wait deadlines survive cancellation and are
    /// renewed only after returning an actual timeout.
    pub async fn resume<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        g: &mut G,
        provider: &mut impl AsyncFnMut(Request) -> Result<(), Kind>,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.pending().is_some() {
            return Err(Invalid::Pending.into());
        }
        loop {
            let step = self.progress()?.current();
            self.settling.finish(h).await;
            match step {
                None => {
                    if matches!(
                        self.operation(),
                        Some(
                            Operation::Sleep
                                | Operation::Wake
                                | Operation::Recover
                                | Operation::Suspend
                                | Operation::SystemResume
                        )
                    ) {
                        self.check_active(h, g)?;
                    }
                    return self.finish(h);
                }
                Some(Step::Call(request)) => {
                    self.progress()?.pending = Some(request);
                    let result = provider(request).await;
                    self.resolve(request, result.is_ok())?;
                    result.map_err(|e| adapter(e, |k| Fault::Provider(request, k)))?;
                    continue;
                }
                Some(Step::Wait(kind)) => self.input(h, g, kind).await?,
                Some(step) => self.gpio(h, g, step)?,
            }
            self.progress()?.advance();
        }
    }
    fn hold(&mut self, h: &(impl Clock + ?Sized), d: Delay) {
        let time = self.cfg.timeouts.delay(d);
        if !time.is_zero() {
            self.settling.arm(h.now(), time);
        }
    }
    fn write<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Clock + ?Sized),
        g: &mut G,
        pin: Signal,
        on: bool,
        delay: Delay,
    ) -> Result<bool>
    where
        G::Error: BusError,
    {
        if pin == Signal::Power && on {
            // The write may reach the pin before a readback fails.
            self.ever = true;
        }
        let changed = self
            .cfg
            .pins
            .set(g, pin, on)
            .inspect_err(|_| self.hold(h, delay))?;
        if changed {
            self.hold(h, delay);
        }
        Ok(changed)
    }
    fn gpio<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Clock + ?Sized),
        g: &mut G,
        step: Step,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        match step {
            Step::Set(pin, on, d) => {
                if pin == Signal::Dump && !self.progress()?.changed {
                    self.progress()?.changed = self.cfg.pins.read(g, pin)? != on;
                }
                self.write(h, g, pin, on, d)?;
            }
            Step::Delay(d) => {
                if !matches!(d, Delay::Asserted) || self.progress()?.ack {
                    self.hold(h, d);
                }
            }
            Step::SampleWarm => self.progress()?.ack = self.cfg.pins.read(g, Signal::WarmAck)?,
            Step::Toggle if self.progress()?.changed => {
                let initial = self.cfg.pins.read(g, Signal::Active)?;
                let value = *self.progress()?.active.get_or_insert(initial);
                self.write(h, g, Signal::Active, !value, Delay::Pulse)?;
            }
            Step::Untoggle => {
                if let Some(value) = self.progress()?.active {
                    self.write(h, g, Signal::Active, value, Delay::None)?;
                }
            }
            Step::CheckActive if !self.cfg.pins.read(g, Signal::PeerActive)? => {
                self.progress()?.finish();
            }
            Step::KeepLink if self.cfg.pins.read(g, Signal::PeerWake)? => self.progress()?.finish(),
            Step::SampleWake => self.refresh(g)?,
            Step::RequestWake => {
                self.kick(g)?;
            }
            Step::CheckActive | Step::Toggle | Step::KeepLink => {}
            Step::Call(_) | Step::Wait(_) => return Err(Invalid::Sequence.into()),
        }
        Ok(())
    }
    async fn input<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        g: &G,
        kind: Wait,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let pin = match kind {
            Wait::Warm => Signal::WarmAck,
            Wait::Wake => Signal::PeerWake,
            Wait::Active => Signal::PeerActive,
        };
        let bound = self.cfg.timeouts.bound(kind);
        let start = h.now();
        let deadline = *self
            .progress()?
            .deadline
            .get_or_insert_with(|| bound.deadline(start));
        let mut poll = wait::Paced::start(h, kind, bound.with_limit(deadline.since(start)));
        loop {
            if self.cfg.pins.read(g, pin)? {
                if kind == Wait::Wake {
                    self.runtime.peer_wake = true;
                    if !self.progress()?.sampled
                        && matches!(self.operation(), Some(Operation::Boot(_)))
                    {
                        self.hold(h, Delay::Settle);
                    }
                }
                return poll.ready(Ok(()));
            }
            self.progress()?.sampled = true;
            if let Err(timeout) = poll.not_yet(0u8).await {
                self.progress()?.deadline = None;
                let error: Error = timeout.into();
                if kind == Wait::Active
                    || (kind == Wait::Warm
                        && !self.cfg.flags.contains(super::Flags::REQUIRE_WARM_ACK))
                {
                    // linux: power_shutdown_cp and gpio_power_wreset_cp
                    // proceed after the CP_ACTIVE or WRST grace period.
                    hw::ignore(h, kind, Err::<(), _>(error));
                    return Ok(());
                }
                return Err(error);
            }
        }
    }
}
