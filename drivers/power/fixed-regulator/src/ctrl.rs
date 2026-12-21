//! Gate control and timing. linux: drivers/regulator/fixed.c and
//! drivers/regulator/core.c, _regulator_do_enable, _regulator_do_disable.
use crate::{Invalid, Result, error::gate};
use core::{convert::Infallible, time::Duration};
use gpio::{Line, Output};
use hw::{Diag, Instant, Sleep, error::BusError, lifecycle::enter, wait::delay};
use regulator::{Level, Status};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Gate not yet claimed.
    Attached,
    /// Output transaction in progress.
    Driving,
    /// Gate asserted, startup interval pending.
    Settling,
    /// Voltage available.
    On,
    /// Gate disabled.
    Off,
    /// Output level uncertain.
    Failed,
    /// Boot policy restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Driving => Handoff,
        Settling => Configured,
        On => Running,
        Off => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Physical switch delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From asserted gate to usable output.
    pub startup: Duration,
    /// Minimum time from deassertion to reassertion.
    pub off_on: Duration,
}

impl Timing {
    /// No additional delay requested in the resource description.
    pub const LINUX: Self = Self {
        startup: Duration::ZERO,
        off_on: Duration::ZERO,
    };
}
/// Fixed-voltage output resource.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<P> {
    /// Enable line, absent on a permanent supply.
    pub gate: Option<Line<P>>,
    /// Nominal output in microvolts, absent for a switch.
    pub uv: Option<u32>,
    /// Electrical limits.
    pub timing: Timing,
    /// Assert at boot and restore this state on release.
    pub boot_on: bool,
    /// Do not deassert the gate.
    pub always_on: bool,
}

impl Config<Infallible> {
    /// Permanent supply with no host-controlled enable signal.
    #[must_use]
    pub const fn wired(uv: Option<u32>) -> Self {
        Self {
            gate: None,
            uv,
            timing: Timing::LINUX,
            boot_on: true,
            always_on: true,
        }
    }
}
impl<P> Config<P> {
    /// GPIO-controlled output, initially disabled.
    #[must_use]
    pub const fn switched(line: Line<P>, uv: Option<u32>) -> Self {
        Self {
            gate: Some(line),
            uv,
            timing: Timing::LINUX,
            boot_on: false,
            always_on: false,
        }
    }
    /// Check a requested voltage range without changing power.
    #[must_use]
    pub const fn supports(&self, min_uv: u32, max_uv: u32) -> bool {
        match self.uv {
            Some(uv) => uv != 0 && uv >= min_uv && uv <= max_uv,
            None => false,
        }
    }
    /// Physical state after applying the permanent-enable policy.
    #[must_use]
    pub const fn target(&self, requested: bool) -> bool {
        self.gate.is_none() || self.always_on || requested
    }
}
/// One fixed supply, including timing deadlines retained across waits.
pub struct Controller<P> {
    cfg: Config<P>,
    state: State,
    claimed: bool,
    // A dropped or failed output command may already have taken effect.
    attempt: Option<bool>,
    ready: Instant,
    earliest: Instant,
}
impl<P: Copy> Controller<P> {
    /// Attach without driving the enable.
    pub fn new(cfg: Config<P>) -> Result<Self> {
        if cfg.uv == Some(0) {
            return Err(Invalid::Voltage.into());
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            claimed: false,
            attempt: None,
            ready: Instant::ZERO,
            earliest: Instant::ZERO,
        })
    }
    /// Bound supply resource.
    #[must_use]
    pub const fn config(&self) -> Config<P> {
        self.cfg
    }
    /// Most recent transition.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// A bus write that may still need reconciliation.
    #[must_use]
    pub const fn attempt(&self) -> Option<bool> {
        self.attempt
    }
    /// Confirmed output status, absent during an unsettled transition.
    #[must_use]
    pub const fn status(&self) -> Option<Status> {
        match self.state {
            State::On => Some(Status::On),
            State::Off => Some(Status::Off),
            State::Failed => Some(Status::Error),
            _ => None,
        }
    }
    /// Apply the boot policy. Repeat after cancellation or a gate error.
    pub async fn start<B: ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if self.claimed {
            return Err(Invalid::State.into());
        }
        self.apply(g, b, h, self.cfg.boot_on).await?;
        self.claimed = true;
        Ok(())
    }
    /// Apply the requested level. A retry during startup waits only
    /// for the unexpired interval. A different request may supersede it.
    pub async fn set_enabled<B: ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        on: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !self.claimed {
            return Err(Invalid::State.into());
        }
        self.apply(g, b, h, on).await
    }
    async fn apply<B: ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        on: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let on = self.cfg.target(on);
        let Some(line) = self.cfg.gate else {
            if self.state != State::On {
                enter(h, &mut self.state, State::On);
            }
            return Ok(());
        };
        if matches!((self.state, on), (State::On, true) | (State::Off, false)) {
            return Ok(());
        }
        if on && self.state == State::Settling {
            self.settle(h).await;
            return Ok(());
        }
        if on {
            // A cancelled disable may have taken effect at any point
            // before the bus was recovered. Count a full interval.
            if self.attempt == Some(false) {
                self.earliest = h.now().saturating_add(self.cfg.timing.off_on);
                self.attempt = None;
            }
            delay(h, self.earliest.since(h.now())).await;
        }
        self.attempt = Some(on);
        enter(h, &mut self.state, State::Driving);
        if let Err(e) = line.drive(g, b, h, on).await {
            enter(h, &mut self.state, State::Failed);
            return Err(gate(e));
        }
        self.attempt = None;
        if on {
            self.ready = h.now().saturating_add(self.cfg.timing.startup);
            enter(h, &mut self.state, State::Settling);
            self.settle(h).await;
        } else {
            self.earliest = h.now().saturating_add(self.cfg.timing.off_on);
            enter(h, &mut self.state, State::Off);
        }
        Ok(())
    }
    async fn settle(&mut self, h: &(impl Sleep + Diag + ?Sized)) {
        delay(h, self.ready.since(h.now())).await;
        enter(h, &mut self.state, State::On);
    }
    /// Lend one binary provider. Zero withdraws the request, one enables.
    #[must_use]
    pub fn port<'a, G: ?Sized>(&'a mut self, g: &'a mut G) -> Port<'a, P, G> {
        Port {
            controller: self,
            g,
        }
    }
    /// Restore the boot policy before returning the GPIO to its owner.
    pub async fn stop<B: ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        g: &mut G,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        self.set_enabled(g, b, h, self.cfg.boot_on).await?;
        self.claimed = false;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
/// One regulator provider borrowing a configured GPIO.
pub struct Port<'a, P, G: ?Sized> {
    controller: &'a mut Controller<P>,
    g: &'a mut G,
}
impl<B: ?Sized, P: Copy, G: Output<B, Pin = P> + ?Sized> Level<B> for Port<'_, P, G>
where
    G::Error: BusError,
{
    type Error = crate::Error;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u16,
    ) -> Result<()> {
        if level > 1 {
            return Err(Invalid::Level(level).into());
        }
        self.controller.set_enabled(self.g, b, h, level != 0).await
    }
}
