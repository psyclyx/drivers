//! Register programming and PMU coordination.
//! linux: drivers/watchdog/s3c2410_wdt.c.
use crate::{
    Counter, Error, Fault, Invalid, Mode, Result, Snapshot,
    error::pmu,
    regs::{
        EXYNOS_WTMINCNT, S3C2410_WTCLRINT, S3C2410_WTCNT, S3C2410_WTCON, S3C2410_WTCON_ENABLE,
        S3C2410_WTCON_INTEN, S3C2410_WTCON_RSTEN, S3C2410_WTDAT,
    },
};
use core::time::Duration;
use hw::{Barrier, Diag, Fence, Mmio, Reg, lifecycle::enter};
use watchdog::{Route, Router};
/// Hardware PMU bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Cluster {
    /// Cluster zero.
    Zero,
    /// Cluster one.
    One,
}

impl Cluster {
    /// Companion watchdog bank.
    pub const fn other(self) -> Self {
        match self {
            Self::Zero => Self::One,
            Self::One => Self::Zero,
        }
    }
}
/// Watchdog thresholds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Requested timeout in seconds.
    pub seconds: u32,
    /// Companion timeout as percent elapsed.
    pub warning_percent: u8,
}

impl Timeouts {
    /// S3C2410_WATCHDOG_DEFAULT_TIME and MULTISTAGE_WDT_RATIO.
    pub const LINUX: Self = Self {
        seconds: 15,
        warning_percent: 80,
    };
}
/// One primary watchdog with an optional warning timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// PMU bank of the primary timer.
    pub cluster: Cluster,
    /// Input frequency in Hz.
    pub hz: u32,
    /// Action at primary timeout.
    pub mode: Mode,
    /// Mask the debug acknowledge signal.
    pub mask_debug: bool,
    /// Service deadlines.
    pub timeouts: Timeouts,
}

impl Config {
    /// Zuma defaults. Use the measured rate clock in Hz.
    pub const fn zuma(hz: u32) -> Self {
        Self {
            cluster: Cluster::Zero,
            hz,
            mode: Mode::Reset,
            mask_debug: true,
            timeouts: Timeouts::LINUX,
        }
    }
    fn timers(self, paired: bool) -> Result<Timers> {
        let primary = Counter::new(self.hz, self.timeouts.seconds)?;
        let warning = if paired {
            Some(primary.warning(self.timeouts.warning_percent)?)
        } else {
            None
        };
        Ok(Timers { primary, warning })
    }
}
#[derive(Clone, Copy)]
struct Timers {
    primary: Counter,
    warning: Option<Counter>,
}
/// Hardware state before handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Startup {
    /// Timer registers.
    pub timer: Snapshot,
    /// Firmware routing.
    pub route: Route,
    /// Watchdog reset latched in PMU.
    pub reset_cause: bool,
}

/// Snapshot taken by start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Primary timer.
    pub primary: Startup,
    /// Companion timer if present.
    pub warning: Option<Startup>,
}

/// Delivered interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// Interrupt source.
    pub cluster: Cluster,
    /// State before acknowledging.
    pub timer: Snapshot,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No changes yet.
    New,
    /// Updating timers and routes.
    Changing,
    /// Periodic refresh expected.
    Armed,
    /// Handed to platform sleep.
    Sleeping,
    /// Waiting for reset.
    Restart,
    /// Both timers idle and routing restored.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Armed => Running,
        Sleeping => Stopped,
        Restart => Running,
        Stopped => Stopped,
    }
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn set(m: &impl Mmio, h: &(impl Barrier + ?Sized), r: Reg<u32>, v: u32) -> Result<()> {
    m.write(r, v);
    h.fence(Fence::Full);
    if read(m, r)? != v {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
fn snapshot(m: &impl Mmio) -> Result<Snapshot> {
    Ok(Snapshot {
        control: read(m, S3C2410_WTCON)?,
        reload: read(m, S3C2410_WTDAT)? as u16,
        remaining: read(m, S3C2410_WTCNT)? as u16,
        window: read(m, EXYNOS_WTMINCNT)?,
    })
}
fn startup(m: &impl Mmio, router: &impl Router, cluster: Cluster) -> Result<Startup> {
    let bank = cluster as u8;
    Ok(Startup {
        timer: snapshot(m)?,
        route: router.route(bank).map_err(pmu)?,
        reset_cause: router.reset_cause(bank).map_err(pmu)?,
    })
}
fn clear(m: &impl Mmio) -> Result<()> {
    m.write(S3C2410_WTCLRINT, 1);
    read(m, S3C2410_WTCON)?;
    Ok(())
}
fn disable(m: &impl Mmio, h: &(impl Barrier + ?Sized)) -> Result<()> {
    let off = read(m, S3C2410_WTCON)?
        & !(S3C2410_WTCON_ENABLE | S3C2410_WTCON_RSTEN | S3C2410_WTCON_INTEN);
    set(m, h, S3C2410_WTCON, off)?;
    clear(m)
}
fn program(
    m: &impl Mmio,
    h: &(impl Barrier + ?Sized),
    counter: Counter,
    mode: Mode,
    debug: bool,
) -> Result<()> {
    let control = counter.control(read(m, S3C2410_WTCON)?, mode, debug);
    set(m, h, EXYNOS_WTMINCNT, counter.window())?;
    set(m, h, S3C2410_WTDAT, u32::from(counter.count()))?;
    set(m, h, S3C2410_WTCNT, u32::from(counter.count()))?;
    set(m, h, S3C2410_WTCON, control)
}
fn refresh(m: &impl Mmio, h: &(impl Barrier + ?Sized), counter: Counter) -> Result<()> {
    m.write(S3C2410_WTCNT, u32::from(counter.count()));
    h.fence(Fence::Full);
    if read(m, S3C2410_WTCON)? & S3C2410_WTCON_ENABLE == 0 {
        return Err(Fault::Disabled.into());
    }
    Ok(())
}
fn select<'a, M>(
    m: &'a M,
    warning: Option<&'a M>,
    primary: Cluster,
    source: Cluster,
) -> Result<&'a M> {
    if primary == source {
        Ok(m)
    } else {
        warning.ok_or_else(|| Invalid::Cluster.into())
    }
}
/// IRQ context for the timers. The caller identifies the asserted
/// line because these watchdogs have no readable IRQ status register.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<M> {
    m: M,
    warning: Option<M>,
    primary: Cluster,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture and clear a delivered interrupt without petting the watchdog.
    pub fn take_irq(&self, cluster: Cluster) -> Result<Event> {
        let m = select(&self.m, self.warning.as_ref(), self.primary, cluster)?;
        let timer = snapshot(m)?;
        clear(m)?;
        Ok(Event { cluster, timer })
    }
}
/// Watchdog owner.
pub struct Controller<M> {
    m: M,
    warning: Option<M>,
    cfg: Config,
    timers: Timers,
    state: State,
    detected: Option<Detected>,
}
impl<M: Mmio> Controller<M> {
    /// Validate both counters before accessing either mapping.
    pub fn new(m: M, warning: Option<M>, cfg: Config) -> Result<Self> {
        let timers = cfg.timers(warning.is_some())?;
        Ok(Self {
            m,
            warning,
            cfg,
            timers,
            state: State::New,
            detected: None,
        })
    }
    /// Firmware state at the most recent handoff.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active configuration for normal operation.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Interrupt acknowledgement handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            m: self.m.clone(),
            warning: self.warning.clone(),
            primary: self.cfg.cluster,
        }
    }
    /// Sample current registers and count.
    pub fn snapshot(&self, cluster: Cluster) -> Result<Snapshot> {
        snapshot(select(
            &self.m,
            self.warning.as_ref(),
            self.cfg.cluster,
            cluster,
        )?)
    }
    fn disable(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        disable(&self.m, h)?;
        if let Some(w) = &self.warning {
            disable(w, h)?;
        }
        Ok(())
    }
    fn arm(
        &mut self,
        r: &mut impl Router,
        h: &(impl Barrier + Diag + ?Sized),
        cfg: Config,
    ) -> Result<()> {
        let timers = cfg.timers(self.warning.is_some())?;
        self.disable(h)?;
        r.set_route(
            cfg.cluster as u8,
            Route {
                count: true,
                reset: cfg.mode != Mode::Interrupt,
            },
        )
        .map_err(pmu)?;
        if self.warning.is_some() {
            r.set_route(
                cfg.cluster.other() as u8,
                Route {
                    count: true,
                    reset: false,
                },
            )
            .map_err(pmu)?;
        }
        program(&self.m, h, timers.primary, cfg.mode, cfg.mask_debug)?;
        if let Some((w, count)) = self.warning.as_ref().zip(timers.warning) {
            program(w, h, count, Mode::Interrupt, cfg.mask_debug)?;
        }
        self.cfg = cfg;
        self.timers = timers;
        enter(h, &mut self.state, State::Armed);
        Ok(())
    }
    /// Save boot status and routing before disabling either timer.
    pub fn start(
        &mut self,
        r: &mut impl Router,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let cluster = self.cfg.cluster;
        let detected = Detected {
            primary: startup(&self.m, r, cluster)?,
            warning: self
                .warning
                .as_ref()
                .map(|m| startup(m, r, cluster.other()))
                .transpose()?,
        };
        self.detected = Some(detected);
        self.arm(r, h, self.cfg)?;
        Ok(detected)
    }
    /// Change rates and thresholds. Timer mappings and roles stay fixed.
    pub fn configure(
        &mut self,
        r: &mut impl Router,
        h: &(impl Barrier + Diag + ?Sized),
        cfg: Config,
    ) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        if self.cfg.cluster != cfg.cluster {
            return Err(Invalid::Cluster.into());
        }
        self.arm(r, h, cfg)
    }
    /// Service the pretimeout first, then the primary timer.
    pub fn ping(&mut self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        if let Some((w, count)) = self.warning.as_ref().zip(self.timers.warning) {
            refresh(w, b, count)?;
        }
        refresh(&self.m, b, self.timers.primary)
    }
    /// Service only the expired interrupt timer. An IRQ on a reset timer
    /// leaves the reset pending.
    pub fn on_irq(&mut self, b: &(impl Barrier + ?Sized), event: Event) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        if event.cluster == self.cfg.cluster {
            if self.cfg.mode == Mode::Interrupt {
                refresh(&self.m, b, self.timers.primary)?;
            }
            Ok(())
        } else {
            let (w, c) = self
                .warning
                .as_ref()
                .zip(self.timers.warning)
                .ok_or(Invalid::Cluster)?;
            refresh(w, b, c)
        }
    }
    /// Refresh before platform sleep. Hardware remains armed.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.ping(h)?;
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }
    /// Recover timer registers and PMU routes even after context loss.
    pub fn resume(
        &mut self,
        r: &mut impl Router,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<()> {
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        self.arm(r, h, self.cfg)
    }
    /// Arm an unconditional short reset. Return the nominal interval so
    /// the caller can bound its wait for reset before using a fallback.
    pub fn restart(
        &mut self,
        r: &mut impl Router,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<Duration> {
        if !matches!(self.state, State::Armed | State::Sleeping) {
            return Err(Invalid::State.into());
        }
        let duration = Counter::RESTART
            .duration(self.cfg.hz)
            .ok_or(Invalid::Timing)?;
        self.disable(h)?;
        r.set_route(
            self.cfg.cluster as u8,
            Route {
                count: true,
                reset: true,
            },
        )
        .map_err(pmu)?;
        program(&self.m, h, Counter::RESTART, Mode::Reset, false)?;
        enter(h, &mut self.state, State::Restart);
        Ok(duration)
    }
    /// Stop and clear both timers. Restore inherited PMU settings.
    /// Safe to retry following interrupted timer or PMU programming.
    pub fn stop(&mut self, r: &mut impl Router, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        let saved = self.detected.ok_or(Invalid::State)?;
        self.disable(h)?;
        if let Some(s) = saved.warning {
            r.set_route(self.cfg.cluster.other() as u8, s.route)
                .map_err(pmu)?;
        }
        r.set_route(self.cfg.cluster as u8, saved.primary.route)
            .map_err(pmu)?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<M: Mmio> watchdog::Watchdog for Controller<M> {
    type Error = Error;
    fn ping(&mut self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        Self::ping(self, b)
    }
}
