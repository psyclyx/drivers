//! Supply order, IRQ and reset operations.
use crate::{Invalid, Result, Unsupported, error::provider};
use core::time::Duration;
use gpio::{Interrupt, Line, Trigger};
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, wait::delay};
use regulator::{Level, Settle};
use touch::power::{Mode, Platform};

/// Pulse a dedicated reset. Do not share this line with a live display
/// without externally coordinating both clients.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reset<P> {
    /// Logical assertion polarity.
    pub line: Line<P>,
    /// Minimum asserted duration.
    pub hold: Duration,
    /// Minimum time from deassertion to communication.
    pub settle: Duration,
}

/// One supply control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source<P> {
    /// Nonzero minimum level, supplied by the next provider in the array.
    Vote(u16),
    /// GPIO enable output.
    Gate(Line<P>),
}
/// Enable in array order, disable in reverse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rail<P> {
    /// Electrical control.
    pub source: Source<P>,
    /// Minimum interval after enabling.
    pub on: Duration,
    /// Minimum interval after disabling.
    pub off: Duration,
}
/// Connections chosen by the platform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<P, const N: usize = 2> {
    /// Attention input with logical assertion polarity.
    pub irq: Line<P>,
    /// Physical interrupt sense.
    pub trigger: Trigger,
    /// Dedicated reset, when available.
    pub reset: Option<Reset<P>>,
    /// Distinct votes or GPIO gates in enable order.
    pub rails: [Rail<P>; N],
}
impl<P: Copy + Eq, const N: usize> Config<P, N> {
    pub(crate) fn providers(&self) -> Result<usize> {
        let irq = self.irq;
        if !self.trigger.asserted(irq.active_low, !irq.active_low) {
            return Err(Invalid::Trigger.into());
        }
        let reset = self.reset.map(|r| r.line.pin);
        if reset == Some(irq.pin) {
            return Err(Invalid::Pin.into());
        }
        let mut n = 0;
        for (i, r) in self.rails.iter().enumerate() {
            match r.source {
                Source::Vote(0) => return Err(Invalid::Level.into()),
                Source::Vote(_) => n += 1,
                Source::Gate(line) => {
                    if line.pin == irq.pin
                        || reset == Some(line.pin)
                        || self.rails[..i]
                            .iter()
                            .any(|q| matches!(q.source,Source::Gate(out) if out.pin==line.pin))
                    {
                        return Err(Invalid::Pin.into());
                    }
                }
            }
        }
        Ok(n)
    }
}

/// State of the supply requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No request held.
    Off,
    /// Some requests may be in flight. Withdraw after interruption.
    Starting,
    /// All active requests and delays complete.
    Powered,
    /// Withdrawal in progress. Retry after interruption.
    Stopping,
}
hw::staged! { State{Off=>Stopped,Starting=>Handoff,Powered=>Running,Stopping=>Handoff,} }

/// IRQ delivery state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delivery {
    /// Initial or uncertain. Quiesce before changing pins.
    Unknown,
    /// Physically masked with the host synchronization complete.
    Masked,
    /// Interrupt forwarding enabled.
    Armed,
}

/// Read-only IRQ view. Acknowledgement and parent routing remain with
/// the host.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<P>(Line<P>);
impl<P: Copy> IrqHandle<P> {
    /// Sample through a controller's detached level reader.
    #[inline]
    pub fn sample<E: BusError>(
        &self,
        read: impl FnOnce(P) -> core::result::Result<bool, E>,
    ) -> Result<bool> {
        Ok(self.0.invert_if_needed(read(self.0.pin).map_err(provider)?))
    }
}

// A failed write or interrupted wait leaves the edge uncertain until
// a fresh pulse completes or the owner withdraws power.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pulse {
    Idle,
    Asserting,
    Releasing,
}

/// Persistent progress, independent of the transport borrows.
pub struct Controller<P, const N: usize = 2> {
    cfg: Config<P, N>,
    providers: usize,
    state: State,
    delivery: Delivery,
    selected: Option<Mode>,
    held: usize,
    votes: usize,
    pulse: Pulse,
    reset_delay: Settle,
}

impl<P: Copy + Eq, const N: usize> Controller<P, N> {
    /// Validate the connections without touching hardware.
    pub fn new(cfg: Config<P, N>) -> Result<Self> {
        Ok(Self {
            providers: cfg.providers()?,
            cfg,
            state: State::Off,
            delivery: Delivery::Unknown,
            selected: None,
            held: 0,
            votes: 0,
            pulse: Pulse::Idle,
            reset_delay: Settle::new(),
        })
    }
    /// Supply progress.
    pub const fn state(&self) -> State {
        self.state
    }
    /// IRQ forwarding.
    pub const fn delivery(&self) -> Delivery {
        self.delivery
    }
    /// Last confirmed pin state, if known.
    pub const fn selected(&self) -> Option<Mode> {
        self.selected
    }
    /// Number of controls still requiring withdrawal.
    pub const fn held(&self) -> usize {
        self.held
    }
    /// Detached level translation for the IRQ handler.
    pub const fn irq_handle(&self) -> IrqHandle<P> {
        IrqHandle(self.cfg.irq)
    }
    /// Borrow a bank, one provider per vote in array order and their
    /// transport. Use an empty [`regulator::FixedLevel`] slice for a
    /// GPIO-only configuration. `select` may program any required pad
    /// states on the borrowed bank. `drain` synchronizes queued handlers
    /// after masking the pin, before GPIO acknowledgement.
    pub fn port<'a, G, V, B: ?Sized, S, D>(
        &'a mut self,
        pins: &'a mut G,
        providers: &'a mut [V],
        bus: &'a mut B,
        select: S,
        drain: D,
    ) -> Result<Port<'a, P, N, G, V, B, S, D>>
    where
        G: Interrupt<Pin = P> + ?Sized,
        G::Error: BusError,
        V: Level<B>,
        S: FnMut(&mut G, Mode) -> core::result::Result<(), Kind>,
        D: AsyncFnMut() -> core::result::Result<(), Kind>,
    {
        if providers.len() != self.providers {
            return Err(Invalid::Providers.into());
        }
        Ok(Port {
            c: self,
            pins,
            providers,
            bus,
            select,
            drain,
        })
    }
}

/// Borrowed adapter implementing the [`Platform`] contract.
pub struct Port<'a, P, const N: usize, G: ?Sized, V, B: ?Sized, S, D> {
    c: &'a mut Controller<P, N>,
    pins: &'a mut G,
    providers: &'a mut [V],
    bus: &'a mut B,
    select: S,
    drain: D,
}
impl<P: Copy, const N: usize, G: Interrupt<Pin = P> + ?Sized, V: Level<B>, B: ?Sized, S, D>
    Port<'_, P, N, G, V, B, S, D>
where
    G::Error: BusError,
{
    // Count a supply before issuing its enable. A dropped future can
    // leave a partially committed vote or a settling gate.
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail<P>,
        on: bool,
    ) -> Result<()> {
        let c = &mut *self.c;
        if on {
            c.held += 1;
            if matches!(rail.source, Source::Vote(_)) {
                c.votes += 1;
            }
        }
        match rail.source {
            Source::Gate(line) => line.write(self.pins, on).map_err(provider)?,
            Source::Vote(level) => self.providers[c.votes - 1]
                .level(self.bus, h, if on { level } else { 0 })
                .await
                .map_err(provider)?,
        }
        delay(h, if on { rail.on } else { rail.off }).await;
        if !on {
            c.held -= 1;
            if matches!(rail.source, Source::Vote(_)) {
                c.votes -= 1;
            }
        }
        Ok(())
    }

    fn check(&self) -> Result<()> {
        if self.c.state != State::Powered
            || self.c.delivery != Delivery::Masked
            || self.c.selected != Some(Mode::Active)
        {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
}

impl<P: Copy, const N: usize, G: Interrupt<Pin = P> + ?Sized, V: Level<B>, B: ?Sized, S, D> Platform
    for Port<'_, P, N, G, V, B, S, D>
where
    G::Error: BusError,
    S: FnMut(&mut G, Mode) -> core::result::Result<(), Kind>,
    D: AsyncFnMut() -> core::result::Result<(), Kind>,
{
    type Error = crate::Error;
    async fn quiesce<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        // linux: syna_tcm2.c syna_dev_suspend, disable_irq plus
        // synchronize_irq. A level can remain active until serviced.
        self.c.delivery = Delivery::Unknown;
        let pin = self.c.cfg.irq.pin;
        self.pins.mask(pin).map_err(provider)?;
        (self.drain)().await.map_err(provider)?;
        // A pin-state callback can release reset as soon as we return.
        self.c.reset_delay.finish(h).await;
        self.pins.take_irq(pin).map_err(provider)?;
        self.c.delivery = Delivery::Masked;
        Ok(())
    }
    async fn supplies<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        // linux: syna_tcm2_platform_spi.c syna_spi_enable_regulator,
        // syna_spi_power_on. Legacy synaptics_tcm_core.c orders the bus
        // provider before the analog supply. The host supplies the order.
        if self.c.delivery != Delivery::Masked {
            return Err(Invalid::State.into());
        }
        if on {
            match self.c.state {
                State::Powered => return Ok(()),
                State::Off => (),
                State::Starting | State::Stopping => return Err(Invalid::State.into()),
            }
            enter(h, &mut self.c.state, State::Starting);
            while self.c.held < N {
                self.set(h, self.c.cfg.rails[self.c.held], true).await?;
            }
            enter(h, &mut self.c.state, State::Powered);
        } else if self.c.state != State::Off {
            if self.c.selected != Some(Mode::Released) {
                return Err(Invalid::State.into());
            }
            if self.c.state == State::Starting && self.c.held > 0 {
                // A cancelled enable can leave its settling timer incomplete.
                delay(h, self.c.cfg.rails[self.c.held - 1].on).await;
            }
            enter(h, &mut self.c.state, State::Stopping);
            while self.c.held > 0 {
                self.set(h, self.c.cfg.rails[self.c.held - 1], false)
                    .await?;
            }
            self.c.pulse = Pulse::Idle;
            enter(h, &mut self.c.state, State::Off);
        }
        Ok(())
    }
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.check()?;
        let r = self.c.cfg.reset.ok_or(Unsupported::Reset)?;
        // linux: syna_spi_hw_reset. A retry may assert the same level
        // again, but must respect recovery after a possible release.
        if self.c.pulse == Pulse::Releasing {
            self.c.reset_delay.finish(h).await;
        }
        self.c.pulse = Pulse::Asserting;
        self.c.reset_delay.arm(r.hold);
        r.line.write(self.pins, true).map_err(provider)?;
        self.c.reset_delay.finish(h).await;

        self.c.pulse = Pulse::Releasing;
        self.c.reset_delay.arm(r.settle);
        r.line.write(self.pins, false).map_err(provider)?;
        self.c.reset_delay.finish(h).await;
        self.c.pulse = Pulse::Idle;
        Ok(())
    }
    fn select(&mut self, mode: Mode) -> Result<()> {
        if self.c.delivery != Delivery::Masked
            || self.c.reset_delay.pending()
            || ((self.c.state != State::Powered || self.c.pulse != Pulse::Idle)
                && mode != Mode::Released)
        {
            return Err(Invalid::State.into());
        }
        self.c.selected = None;
        (self.select)(self.pins, mode).map_err(provider)?;
        self.c.selected = Some(mode);
        Ok(())
    }
    fn asserted(&self) -> Result<bool> {
        self.c.cfg.irq.read(self.pins).map_err(provider)
    }
    fn enable(&mut self) -> Result<bool> {
        self.check()?;
        if self.c.pulse != Pulse::Idle {
            return Err(Invalid::State.into());
        }
        self.c.delivery = Delivery::Unknown;
        self.pins
            .interrupt(self.c.cfg.irq.pin, self.c.cfg.trigger)
            .map_err(provider)?;
        self.c.delivery = Delivery::Armed;
        self.asserted()
    }
}
