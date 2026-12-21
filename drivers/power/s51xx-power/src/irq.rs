//! GPIO interrupt and system-suspend interlocks.
//!
//! linux: modem_ctrl_s5100.c ap_wakeup_handler, cp_active_handler,
//! cp_wrst_handler, s5100_pm_notifier and s5100_call_state_notifier.
use crate::{
    Controller, Fault, Flags, Invalid, Operation, Result, Signal, State, Unsupported,
    error::adapter,
};
use gpio::{Gpio, Interrupt, Level, Line, Trigger};
use hw::{Diag, error::BusError, lifecycle::enter};

/// Interrupting CP inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// CP2AP_WAKEUP.
    Wake,
    /// CP2AP_CP_ACTIVE.
    Active,
    /// CP2AP_CP_WRST_N during voice calls.
    Warm,
}
impl Source {
    /// GPIO used by this source.
    pub const fn signal(self) -> Signal {
        match self {
            Self::Wake => Signal::PeerWake,
            Self::Active => Signal::PeerActive,
            Self::Warm => Signal::WarmAck,
        }
    }
}
/// A sampled level pending delivery to the worker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct Irq {
    source: Source,
    generation: u64,
    level: bool,
}
impl Irq {
    /// Interrupt source.
    pub const fn source(self) -> Source {
        self.source
    }
    /// Logical assertion, after line inversion.
    pub const fn level(self) -> bool {
        self.level
    }
}
/// Interrupt route. Mask the input before sampling. Reacquire the
/// handle after [`Controller::on_irq`] and any power transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrqHandle<P> {
    source: Source,
    line: Line<P>,
    generation: u64,
    active: bool,
    wake: bool,
}
pub(crate) const fn trigger<P: Copy>(line: Line<P>, active: bool) -> Trigger {
    line.trigger(if active { Trigger::Low } else { Trigger::High })
}
impl<P: Copy> IrqHandle<P> {
    /// Pin on the GPIO controller.
    pub const fn pin(self) -> P {
        self.line.pin
    }
    /// Physical polarity of the next expected level.
    pub const fn trigger(self) -> Trigger {
        trigger(self.line, self.active)
    }
    /// May this input wake the application processor?
    pub const fn wake(self) -> bool {
        self.wake
    }
    fn event(self, level: bool) -> Irq {
        Irq {
            source: self.source,
            generation: self.generation,
            level,
        }
    }

    /// With the parent masked and synchronized, enable the next logical
    /// level. Deliver a returned event immediately. The source then stays
    /// masked until the next arm. On failure keep the parent masked and
    /// call [`Self::mask`] to reconcile GPIO delivery.
    pub fn arm<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(
        self,
        g: &mut G,
    ) -> Result<Option<Irq>> {
        let state = self
            .line
            .arm_level(g, !self.active)
            .map_err(|e| adapter(e, |k| Fault::Pin(self.source.signal(), k)))?;
        Ok((state == Level::Pending).then(|| self.event(!self.active)))
    }

    /// Mask and acknowledge the GPIO on the serialized worker, then
    /// sample. Deliver before obtaining a fresh handle for this source.
    pub fn mask<G: Interrupt<Pin = P, Error: BusError> + ?Sized>(self, g: &mut G) -> Result<Irq> {
        let map = |e| adapter(e, |k| Fault::Pin(self.source.signal(), k));
        g.mask(self.pin()).map_err(map)?;
        let pending = g.take_irq(self.pin()).map_err(map)?;
        self.capture(g, pending)
    }

    /// Combine an acknowledged latch from this input with a new logical
    /// level. Linux's cp_active_handler treats a latched active drop as a
    /// crash even if the pin has recovered by the time the worker runs.
    /// Wake and warm-reset handshakes use their current sampled levels.
    pub fn capture<G: Gpio<Pin = P> + ?Sized>(self, g: &G, pending: bool) -> Result<Irq>
    where
        G::Error: BusError,
    {
        let level = self
            .line
            .read(g)
            .map_err(|e| adapter(e, |k| Fault::Pin(self.source.signal(), k)))?;
        Ok(self.event(level && !(self.source == Source::Active && pending)))
    }

    /// Sample once without a pending latch. If the GPIO handler
    /// acknowledged a source use [`Self::capture`] instead.
    pub fn take_irq<G: Gpio<Pin = P> + ?Sized>(self, g: &G) -> Result<Irq>
    where
        G::Error: BusError,
    {
        self.capture(g, false)
    }
}
/// Pending runtime link work, derived from the last sampled level.
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Work {
    /// Bring the link back with [`Operation::Wake`].
    Wake,
    /// Attempt [`Controller::idle`] after stopping new traffic.
    Sleep,
}
/// Result of delivering a masked interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum Event {
    /// Queue a link transition on the worker.
    Link(Work),
    /// Leave the input masked until system resume.
    Deferred,
    /// New warm-reset suspend hold.
    Hold(bool),
    /// CP active deasserted. Stop traffic and prepare recovery.
    Crash,
    /// Level already reflected in controller state.
    Unchanged,
}
#[derive(Default)]
pub(crate) struct Runtime {
    generation: [u64; 3],
    pub(crate) suspended: bool,
    deferred: bool,
    requested: bool,
    voice: bool,
    warm: bool,
    pub(crate) peer_wake: bool,
    pub(crate) inhibit_l1: bool,
}
impl Runtime {
    pub(crate) fn invalidate(&mut self) {
        for v in &mut self.generation {
            *v = v.wrapping_add(1);
        }
    }
    pub(crate) fn reset(&mut self) {
        self.invalidate();
        *self = Self {
            generation: self.generation,
            ..Self::default()
        };
    }
    fn advance(&mut self, s: Source) {
        let v = &mut self.generation[s as usize];
        *v = v.wrapping_add(1);
    }
    pub(crate) fn finish(&mut self, operation: Operation) {
        match operation {
            Operation::Suspend => self.suspended = true,
            Operation::Wake => self.requested = false,
            Operation::L1(on) => self.inhibit_l1 = !on,
            Operation::SystemResume => {
                self.suspended = false;
                self.deferred = false;
            }
            Operation::Start | Operation::Stop | Operation::Shutdown | Operation::Reset(_) => {
                self.reset();
            }
            _ => {}
        }
    }
    pub(crate) fn busy(&self) -> bool {
        self.requested || self.warm || (!self.voice && self.peer_wake)
    }
}
impl<P: Copy + Eq> Controller<P> {
    /// Complete boot after the IPC client has processed PHONE_START
    /// and delivered INIT_END. Arm the new sideband handles afterward.
    pub fn online<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Diag + ?Sized),
        g: &G,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state != State::Booting {
            return Err(Invalid::State.into());
        }
        self.check_active(h, g)?;
        self.refresh_wake(g)?;
        self.runtime.invalidate();
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Acquire the route for one input. Disabled inputs, including a
    /// deferred wake source, have no route.
    pub fn irq_handle(&self, source: Source) -> Option<IrqHandle<P>> {
        if !matches!(self.state, State::Online | State::Asleep) {
            return None;
        }
        let active = match source {
            Source::Wake if !self.runtime.deferred => self.runtime.peer_wake,
            Source::Warm if self.runtime.voice && self.cfg.flags.contains(Flags::WATCH_WARM) => {
                self.runtime.warm
            }
            Source::Active => true,
            _ => return None,
        };
        Some(IrqHandle {
            source,
            line: self.cfg.pins.line(source.signal())?,
            generation: self.runtime.generation[source as usize],
            active,
            wake: source != Source::Active || !self.cfg.flags.contains(Flags::ACTIVE_NO_WAKE),
        })
    }
    /// Deliver exactly one snapshot. Reacquire the handle and rearm
    /// the opposite level if enabled. On a crash mask all inputs.
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), irq: Irq) -> Result<Event> {
        let expected = self.irq_handle(irq.source).ok_or(Invalid::Stale)?;
        if expected.generation != irq.generation {
            return Err(Invalid::Stale.into());
        }
        self.runtime.advance(irq.source);
        Ok(match irq.source {
            Source::Active if !irq.level => {
                self.crash(h);
                Event::Crash
            }
            Source::Active => Event::Unchanged,
            Source::Warm => {
                self.runtime.warm = irq.level;
                Event::Hold(irq.level)
            }
            Source::Wake => {
                self.runtime.peer_wake = irq.level;
                if self.runtime.suspended {
                    self.runtime.deferred = true;
                    Event::Deferred
                } else {
                    self.work().map_or(Event::Unchanged, Event::Link)
                }
            }
        })
    }
    /// Update the AP suspend exception for a voice call. Synchronize
    /// any warm-reset handler before disabling the exception.
    pub fn voice<G: Gpio<Pin = P> + ?Sized>(&mut self, g: &G, on: bool) -> Result<()>
    where
        G::Error: BusError,
    {
        if !self.cfg.flags.contains(Flags::VOICE) {
            return Err(Unsupported::Policy.into());
        }
        if !matches!(self.state, State::Online | State::Asleep) || self.runtime.suspended {
            return Err(Invalid::State.into());
        }
        let warm = on
            && self.cfg.flags.contains(Flags::WATCH_WARM)
            && self.cfg.pins.read(g, Signal::WarmAck)?;
        self.runtime.advance(Source::Warm);
        self.runtime.voice = on;
        self.runtime.warm = warm;
        Ok(())
    }
    /// System suspend has committed and requires [`Operation::SystemResume`].
    pub const fn suspended(&self) -> bool {
        self.runtime.suspended
    }
    // With parent IRQs masked there can be a crash between the last
    // active sample and the end of a sleep or wake transition.
    pub(crate) fn check_active<G: Gpio<Pin = P> + ?Sized>(
        &mut self,
        h: &(impl Diag + ?Sized),
        g: &G,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !self.cfg.pins.read(g, Signal::PeerActive)? {
            self.crash(h);
            return Err(Fault::Crash.into());
        }
        Ok(())
    }
    // A synchronous sample supersedes any detached capture of the pin
    // even if the attempted transition is subsequently declined.
    pub(crate) fn refresh_wake<G: Gpio<Pin = P> + ?Sized>(&mut self, g: &G) -> Result<()>
    where
        G::Error: BusError,
    {
        self.runtime.peer_wake = self.cfg.pins.read(g, Signal::PeerWake)?;
        self.runtime.advance(Source::Wake);
        Ok(())
    }
    pub(crate) fn refresh<G: Gpio<Pin = P> + ?Sized>(&mut self, g: &G) -> Result<()>
    where
        G::Error: BusError,
    {
        self.refresh_wake(g)?;
        if self.runtime.voice && self.cfg.flags.contains(Flags::WATCH_WARM) {
            self.runtime.warm = self.cfg.pins.read(g, Signal::WarmAck)?;
            self.runtime.advance(Source::Warm);
        }
        Ok(())
    }
    /// Should the host keep the application processor awake? A voice
    /// call releases the ordinary link hold, subject to warm reset.
    pub fn blocks_suspend(&self) -> bool {
        match self.state {
            State::New | State::Stopped => false,
            State::Online | State::Asleep => {
                self.runtime.busy() || (!self.runtime.voice && self.state == State::Online)
            }
            _ => true,
        }
    }
    /// Outstanding link action after an interrupt or system resume.
    pub fn work(&self) -> Option<Work> {
        if self.runtime.suspended {
            return None;
        }
        match (self.state, self.runtime.peer_wake) {
            (State::Online, false) => Some(Work::Sleep),
            (State::Asleep, true) => Some(Work::Wake),
            _ => None,
        }
    }
    /// Request wake for deferred host traffic. No duplicate edge is
    /// sent if either wake line is high. Start [`Operation::Wake`] once
    /// the indication arrives or use its bounded wait immediately.
    /// Keep system suspend blocked until [`Operation::Wake`] succeeds
    /// or the peer is reset, including on uncertain GPIO delivery.
    pub fn request_wake<G: Gpio<Pin = P> + ?Sized>(&mut self, g: &mut G) -> Result<bool>
    where
        G::Error: BusError,
    {
        if self.state != State::Asleep || self.runtime.suspended {
            return Err(Invalid::State.into());
        }
        self.runtime.requested = true;
        self.kick(g)
    }
    pub(crate) fn kick<G: Gpio<Pin = P> + ?Sized>(&mut self, g: &mut G) -> Result<bool>
    where
        G::Error: BusError,
    {
        self.refresh_wake(g)?;
        if self.runtime.peer_wake || self.cfg.pins.read(g, Signal::Wake)? {
            return Ok(false);
        }
        self.cfg.pins.set(g, Signal::Wake, true)
    }
}
