//! GPIO key lifecycle and delayed work. linux: gpio_keys.c.
use crate::{
    Action, Batch, Button, Config, Event, Immediate, Invalid, Result, Route, Source, Wake,
    error::pin,
};
use gpio::{Input, Key, Trigger};
use hw::{Diag, Instant, Sleep, error::BusError, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Configured buttons, no state sampled.
    Attached,
    /// Delivering transitions.
    Running,
    /// Wake sources only.
    Suspended,
    /// Interrupts masked.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Suspended => Running,
        Stopped => Stopped,
    }
}

#[derive(Clone, Copy)]
struct StateKey {
    key: Key,
    disabled: bool,
}
impl StateKey {
    fn commit<P: Copy>(&mut self, b: &Button<P>, active: bool) -> Option<Event> {
        self.key.commit(active).and_then(|level| b.event(level))
    }
    #[inline]
    fn edge<P: Copy>(&mut self, b: &Button<P>, now: Instant, suspended: bool) -> Immediate {
        if self.disabled || suspended && b.wake == Wake::Disabled {
            return [None; 2];
        }
        let mut events = [None; 2];
        let pulse = matches!(b.source, Source::Irq);
        // linux: gpio_keys_gpio_isr simulates the press on wake so short
        // taps survive the time needed to bring the GPIO bus back.
        if pulse || suspended && b.action == Action::Key {
            events[0] = self.commit(b, true);
        }
        if pulse && b.debounce.is_zero() {
            events[1] = self.commit(b, false);
        } else {
            self.key.edge(now);
        }
        events
    }
    fn due(&self, now: Instant) -> bool {
        self.key.deadline().is_some_and(|t| t <= now)
    }
}
/// Generic key driver with statically sized per-button state.
pub struct Controller<P, const N: usize> {
    cfg: Config<P, N>,
    keys: [StateKey; N],
    state: State,
}
impl<P: Copy, const N: usize> Controller<P, N> {
    /// Bind the caller's input description without reading hardware.
    pub fn new(cfg: Config<P, N>) -> Result<Self> {
        let mut keys = [StateKey {
            key: Key::new(core::time::Duration::ZERO),
            disabled: false,
        }; N];
        for (k, b) in keys.iter_mut().zip(&cfg.buttons) {
            if matches!(b.source, Source::Irq) && b.action != Action::Key {
                return Err(Invalid::Action.into());
            }
            k.key = Key::new(b.debounce);
        }
        Ok(Self {
            cfg,
            keys,
            state: State::Attached,
        })
    }
    /// Current lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Immutable resource map.
    #[must_use]
    pub const fn config(&self) -> &Config<P, N> {
        &self.cfg
    }
    fn button(&self, index: usize) -> Result<&Button<P>> {
        self.cfg
            .buttons
            .get(index)
            .ok_or_else(|| Invalid::Index(index).into())
    }
    /// Last reported state.
    pub fn pressed(&self, index: usize) -> Result<bool> {
        Ok(self
            .keys
            .get(index)
            .ok_or(Invalid::Index(index))?
            .key
            .pressed())
    }
    /// Trigger and mask for the pin or dedicated interrupt controller.
    pub fn route(&self, index: usize) -> Result<Route> {
        let b = self.button(index)?;
        let wakeup = self.state == State::Suspended && b.wake != Wake::Disabled;
        let enabled = !self.keys[index].disabled && (self.state == State::Running || wakeup);
        let trigger = match b.source {
            Source::Gpio(line) if enabled => {
                if wakeup {
                    b.wake.trigger(line.active_low)
                } else {
                    Some(Trigger::Both)
                }
            }
            _ => None,
        };
        Ok(Route {
            enabled,
            trigger,
            wakeup: wakeup && enabled,
        })
    }
    /// Queue an edge from an acknowledged parent source. Avoid pin
    /// reads here even when hardware debounce is used.
    #[inline]
    pub fn on_irq(&mut self, index: usize, now: Instant) -> Result<Immediate> {
        if !matches!(self.state, State::Running | State::Suspended) {
            return Err(Invalid::State.into());
        }
        let b = self.cfg.buttons.get(index).ok_or(Invalid::Index(index))?;
        Ok(self.keys[index].edge(b, now, self.state == State::Suspended))
    }
    /// Earliest debounce or software release to schedule.
    pub fn deadline(&self) -> Option<Instant> {
        self.keys.iter().filter_map(|k| k.key.deadline()).min()
    }
    /// Keep the worker available until all wake-capable lines are stable.
    #[must_use]
    pub fn stay_awake(&self) -> bool {
        self.keys
            .iter()
            .zip(&self.cfg.buttons)
            .any(|(k, b)| b.wake != Wake::Disabled && k.key.deadline().is_some())
    }
    /// Mask only a source explicitly marked as independent. Release a
    /// held key on disable, and resample a newly enabled GPIO.
    pub fn enable(&mut self, index: usize, on: bool, now: Instant) -> Result<Option<Event>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let b = self.cfg.buttons.get(index).ok_or(Invalid::Index(index))?;
        let k = &mut self.keys[index];
        if on != k.disabled {
            return Ok(None);
        }
        if !b.can_disable {
            return Err(Invalid::Shared.into());
        }
        k.disabled = !on;
        if !on {
            return Ok(k.commit(b, false));
        }
        if matches!(b.source, Source::Gpio(_)) {
            k.key.edge(now);
        }
        Ok(None)
    }
    /// Sample all enabled levels before entering the running state.
    pub async fn start<B: ?Sized, G: Input<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Batch<N>>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let changes = self.scan(g, b, h, true).await?;
        enter(h, &mut self.state, State::Running);
        Ok(changes)
    }
    /// Perform all currently due work. If sampling fails or is cancelled
    /// leave every pending input available for the next call.
    pub async fn service<B: ?Sized, G: Input<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Batch<N>>
    where
        G::Error: BusError,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.scan(g, b, h, false).await
    }
    async fn scan<B: ?Sized, G: Input<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        full: bool,
    ) -> Result<Batch<N>>
    where
        G::Error: BusError,
    {
        let now = h.now();
        let mut levels = [None; N];
        for ((k, button), out) in self.keys.iter().zip(&self.cfg.buttons).zip(&mut levels) {
            if k.disabled {
                continue;
            }
            let due = k.due(now);
            *out = match button.source {
                Source::Gpio(line) if full || due => Some(line.sense(g, b, h).await.map_err(pin)?),
                Source::Irq if due => Some(false),
                _ => None,
            };
        }
        Ok(core::array::from_fn(|i| {
            levels[i].and_then(|v| self.keys[i].commit(&self.cfg.buttons[i], v))
        }))
    }
    /// Use [Self::route] to select the wake edge and mask ordinary keys.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Reconcile wake presses, other pin changes and expired pulses.
    pub async fn resume<B: ?Sized, G: Input<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Batch<N>>
    where
        G::Error: BusError,
    {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let changes = self.scan(g, b, h, true).await?;
        enter(h, &mut self.state, State::Running);
        Ok(changes)
    }
    /// Cancel delayed work and release all pressed keys.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Batch<N> {
        enter(h, &mut self.state, State::Stopped);
        core::array::from_fn(|i| self.keys[i].commit(&self.cfg.buttons[i], false))
    }
}
