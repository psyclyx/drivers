//! Sideband sequencing. The host never touches the sensor data bus.
use crate::{
    Chip, Config, Error, Event, Power, Result, Supply, Touch, Unsupported,
    error::{self, BUSY, CONFIG, STATE},
};
use clock::{Demand, Provider};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{Diag, Instant, Sleep, error::BusError, lifecycle::enter};
use regulator::{Level, Settle};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Setup validated.
    Attached,
    /// Power or reset operation in progress, shutdown required after cancellation.
    Changing,
    /// Goodix supplies settled with reset still asserted.
    Powered,
    /// Powered and accepting interrupts.
    Running,
    /// Wake events only.
    Suspended,
    /// Outputs inactive and votes released.
    Stopped,
    /// Recover by shutting down.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Changing => Handoff,
        Powered => Configured,
        Running => Running,
        Suspended => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Independent host wake sources. The permanent FPC command hold does
/// not interfere with timeout or interrupt release.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Wake {
    /// Explicit FPC command hold.
    pub permanent: bool,
    /// Host command expiration.
    pub command: Option<Instant>,
    /// IRQ or touch expiration.
    pub interrupt: Option<Instant>,
}
impl Wake {
    /// Latest unexpired timed wake hold.
    pub fn deadline(self, now: Instant) -> Option<Instant> {
        self.command.max(self.interrupt).filter(|t| *t > now)
    }
    /// The host must remain awake.
    pub fn held(self, now: Instant) -> bool {
        self.permanent || self.deadline(now).is_some()
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Action {
    Power,
    Start,
    Stop,
    Cycle,
}

// Additional work owed after the current interval. A power cycle adds
// its own off time even if recovery has to retry the last withdrawal.
enum Pending {
    None,
    Enable,
    Disable { cycle: bool },
}

/// Power sequence and IRQ state. Active vote masks include in-flight
/// changes until confirmed released by the provider.
#[must_use]
pub struct Controller<'a, P, I = ()> {
    config: Config<'a, P, I>,
    state: State,
    rails: u8,
    settle: Settle,
    pending: Pending,
    clocks: u8,
    ready: bool,
    irq: bool,
    touching: bool,
    wake: Wake,
}

impl<'a, P: Copy + Eq, I: Copy + Eq> Controller<'a, P, I> {
    /// Check resources without any physical access.
    pub fn new(config: Config<'a, P, I>) -> Result<Self> {
        if !config.valid() {
            return Err(CONFIG);
        }
        Ok(Self {
            config,
            state: State::Attached,
            rails: 0,
            settle: Settle::new(),
            pending: Pending::None,
            clocks: 0,
            ready: false,
            irq: false,
            touching: false,
            wake: Wake::default(),
        })
    }
    /// Current power state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Any SPI clocks still requiring release, including uncertain votes.
    pub const fn voted(&self) -> bool {
        self.clocks != 0
    }
    /// Both optional SPI gates acknowledged.
    pub const fn clocked(&self) -> bool {
        self.ready
    }
    /// Wake sources, including expired deadlines.
    pub const fn wake(&self) -> Wake {
        self.wake
    }
    /// Enable the threaded interrupt and GPIO wake on the platform if true.
    pub const fn armed(&self) -> bool {
        self.irq && matches!(self.state, State::Running | State::Suspended)
    }
    fn live(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn optical(&self) -> Result<()> {
        if self.config.chip != Chip::Goodix {
            return Err(Error::Unsupported(Unsupported::Optical));
        }
        if matches!(self.state, State::Running | State::Suspended) {
            Ok(())
        } else {
            Err(STATE)
        }
    }
    fn finish<H: Diag + ?Sized>(&mut self, h: &H, result: Result<()>, to: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() { to } else { State::Failed },
        );
        result
    }
    async fn switch<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
        on: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        for (i, item) in self.config.rails.iter().enumerate() {
            let bit = 1 << i;
            if !on && self.rails & bit == 0 {
                continue;
            }
            self.rails |= bit;
            if on {
                self.settle.arm(item.delay);
            }
            match item.supply {
                Supply::Enable(line) => line.write(power.gpio, on).map_err(error::gpio)?,
                Supply::Regulator { index, level } => power.regulators[usize::from(index)]
                    .level(power.bus, h, if on { level } else { 0 })
                    .await
                    .map_err(error::regulator)?,
                Supply::Automatic => {}
            }
            if on {
                self.settle.finish(h).await;
            } else {
                self.rails &= !bit;
            }
        }
        Ok(())
    }

    // linux: gf_power_on has an additional hold after the loop even
    // on error. Account for the last rail's delay if it might be live.
    async fn finish_dwell<H: Sleep + ?Sized>(&mut self, h: &H) {
        self.settle.finish(h).await;
        if matches!(self.pending, Pending::Enable) {
            self.pending = Pending::None;
            if self.config.chip == Chip::Goodix {
                self.settle.arm(self.config.timeouts.settle);
                self.settle.finish(h).await;
            }
        }
    }

    // Keep power up through the last gf_hw_reset edge's hold or
    // recovery interval, even when its acknowledgement was lost.
    async fn reset_edge<G: Gpio<Pin = P> + ?Sized, H: Sleep + ?Sized>(
        &mut self,
        gpio: &mut G,
        h: &H,
        line: Line<P>,
        asserted: bool,
        wait: Duration,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.settle.arm(wait);
        line.write(gpio, asserted).map_err(error::gpio)?;
        self.settle.finish(h).await;
        Ok(())
    }

    async fn sequence<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
        action: Action,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let t = self.config.timeouts;
        self.finish_dwell(h).await;
        if matches!(self.pending, Pending::Disable { .. }) && self.rails == 0 {
            // Power was already withdrawn. Only its final hold was pending.
            self.pending = Pending::None;
            return Ok(());
        }
        if let Some(r) = self.config.reset {
            r.write(power.gpio, true).map_err(error::gpio)?;
        }
        if matches!(action, Action::Stop | Action::Cycle) {
            let cycle =
                action == Action::Cycle || matches!(self.pending, Pending::Disable { cycle: true });
            self.pending = Pending::Disable { cycle };
            self.switch(power, h, false).await?;
            if self.config.chip == Chip::Goodix {
                // linux: gf_power_off then gf_power_reset.
                self.settle.arm(if cycle {
                    t.settle.saturating_add(t.off)
                } else {
                    t.settle
                });
                self.settle.finish(h).await;
            }
            self.pending = Pending::None;
            if action == Action::Stop {
                return Ok(());
            }
        }
        self.pending = Pending::Enable;
        self.switch(power, h, true).await?;
        self.finish_dwell(h).await;
        if action == Action::Power {
            return Ok(());
        }
        if let Some(reset) = self.config.reset {
            let after = if action == Action::Start {
                self.settle.arm(t.pulse);
                self.settle.finish(h).await;
                t.release
            } else {
                self.settle.arm(t.restore);
                self.settle.finish(h).await;
                t.restart
            };
            self.reset_edge(power.gpio, h, reset, false, after).await?;
        }
        Ok(())
    }
    async fn change<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
        action: Action,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.voted() {
            return Err(BUSY);
        }
        if self.config.rails.iter().any(|r| match r.supply {
            Supply::Regulator { index, .. } => usize::from(index) >= power.regulators.len(),
            _ => false,
        }) {
            return Err(CONFIG);
        }
        enter(h, &mut self.state, State::Changing);
        let result = self.sequence(power, h, action).await;
        let to = match action {
            Action::Stop => {
                self.irq = false;
                self.wake = Wake::default();
                State::Stopped
            }
            Action::Power => {
                self.irq = false;
                State::Powered
            }
            Action::Start | Action::Cycle => State::Running,
        };
        self.touching = false;
        self.finish(h, result, to)
    }
    /// Assert reset, apply the configured power list and complete the normal
    /// reset release. Any partially applied operation is tracked for shutdown.
    pub async fn start<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.change(power, h, Action::Start).await?;
        self.irq = self.config.chip == Chip::Goodix;
        Ok(())
    }
    /// Apply Goodix supplies while holding reset. The caller may vote
    /// clocks in this state. Use [`Self::reset`] to release the sensor and
    /// arm events or [`Self::shutdown`] to withdraw the supplies.
    pub async fn power_up<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        if self.config.chip != Chip::Goodix {
            return Err(Error::Unsupported(Unsupported::Optical));
        }
        self.change(power, h, Action::Power).await
    }
    /// Power down, including recovery after an interrupted transition.
    /// Quiesce lost requests first. Keep the original monotonic clock.
    /// Pending rail, power and reset intervals finish before reversal.
    /// linux: gf_power_off disables supplies in enable order.
    pub async fn shutdown<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.state == State::Stopped {
            return Ok(());
        }
        self.change(power, h, Action::Stop).await
    }
    /// Goodix reset with power removal, off delay and restart.
    pub async fn cycle<G: Gpio<Pin = P>, R: Level<B>, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        power: &mut Power<'_, G, R, B>,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.live()?;
        self.optical()?;
        self.change(power, h, Action::Cycle).await
    }
    /// Goodix short hardware reset. The trusted client must be idle.
    pub async fn reset<G: Gpio<Pin = P> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        gpio: &mut G,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let initial = self.state == State::Powered;
        if !initial {
            self.live()?;
        }
        if self.voted() && !self.clocked() {
            return Err(BUSY);
        }
        let line = self
            .config
            .reset
            .ok_or(Error::Unsupported(Unsupported::Optical))?;
        let t = self.config.timeouts;
        enter(h, &mut self.state, State::Changing);
        self.touching = false;
        let result = match self.reset_edge(gpio, h, line, true, t.pulse).await {
            Ok(()) => self.reset_edge(gpio, h, line, false, t.release).await,
            Err(e) => Err(e),
        };
        self.finish(h, result, State::Running)?;
        if initial {
            self.irq = true;
        }
        Ok(())
    }
    /// Gate the optional SPI clocks. Core then interface, on both transitions.
    /// The caller selects a rate supported exactly by its provider. A failed
    /// or cancelled request leaves `voted` set until a successful release.
    pub async fn clocks<C: Provider<B, Id = I> + ?Sized, B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut C,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let ids = self
            .config
            .clocks
            .ok_or(Error::Unsupported(Unsupported::Clocks))?;
        if on {
            if self.state != State::Powered {
                self.live()?;
            }
            if self.ready {
                return Ok(());
            }
            if self.voted() {
                return Err(BUSY);
            }
        }
        self.ready = false;
        for (bit, id, demand) in [
            (1, ids.core, ids.rate.map_or(Demand::Gate, Demand::Rate)),
            (2, ids.interface, Demand::Gate),
        ] {
            if !on && self.clocks & bit == 0 {
                continue;
            }
            self.clocks |= bit;
            c.request(b, h, id, if on { demand } else { Demand::Off })
                .await
                .map_err(error::clock)?;
            if !on {
                self.clocks &= !bit;
            }
        }
        self.ready = on;
        Ok(())
    }
    /// Set the software delivery and wake gate.
    pub fn arm(&mut self, on: bool) -> Result<()> {
        self.live()?;
        self.irq = on;
        Ok(())
    }
    /// Sample the current logical IRQ assertion without acknowledging it.
    pub fn sample<G: Gpio<Pin = P> + ?Sized>(&self, g: &G) -> Result<bool>
    where
        G::Error: BusError,
    {
        if !matches!(self.state, State::Running | State::Suspended) {
            return Err(STATE);
        }
        self.config.irq.read(g).map_err(error::gpio)
    }
    /// Service a threaded one-shot interrupt. Refresh the timed wake hold.
    pub fn interrupt(&mut self, now: Instant) -> Option<Event> {
        if !self.armed() {
            return None;
        }
        self.hold(now);
        Some(Event::Interrupt)
    }
    fn hold(&mut self, now: Instant) {
        self.wake.interrupt = Some(now.saturating_add(self.config.timeouts.interrupt));
    }
    /// Translate an optical notification from the input driver. Duplicate
    /// states are silent and do not extend the wake hold.
    pub fn touch(&mut self, now: Instant, touch: Touch) -> Result<Option<Event>> {
        self.optical()?;
        if self.touching == touch.down {
            return Ok(None);
        }
        self.touching = touch.down;
        self.hold(now);
        Ok(Some(Event::Touch(touch)))
    }
    /// Forget the last optical transition. linux: GF_IOC_CLEAN_TOUCH_FLAG.
    pub fn clear_touch(&mut self) -> Result<()> {
        self.optical()?;
        self.touching = false;
        Ok(())
    }
    /// Forward display power to the Goodix host client.
    pub fn display(&self, on: bool) -> Result<Event> {
        self.optical()?;
        Ok(Event::Screen(on))
    }
    /// Forward the display's optical readiness notification.
    pub fn ui_ready(&self) -> Result<Event> {
        self.optical()?;
        Ok(Event::Ready)
    }
    /// Update the host's timed command wake hold.
    pub fn timed(&mut self, now: Instant, on: bool) -> Result<()> {
        self.live()?;
        self.wake.command = on.then(|| now.saturating_add(self.config.timeouts.command));
        Ok(())
    }
    /// Hold the host awake during an FPC command, independently of timers.
    pub fn permanent(&mut self, on: bool) -> Result<()> {
        self.live()?;
        if self.config.chip != Chip::Fpc1020 {
            return Err(Error::Unsupported(Unsupported::Permanent));
        }
        self.wake.permanent = on;
        Ok(())
    }
    /// Enter wake mode. Return the input's wake setting.
    pub fn suspend<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<bool> {
        self.live()?;
        if self.voted() || self.wake.held(h.now()) {
            return Err(BUSY);
        }
        enter(h, &mut self.state, State::Suspended);
        Ok(self.irq)
    }
    /// Restore normal command delivery.
    pub fn resume<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Suspended {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
