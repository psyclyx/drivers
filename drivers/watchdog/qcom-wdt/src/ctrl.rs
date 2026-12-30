//! APSS watchdog lifecycle and ordered register operations.
//! linux: drivers/soc/qcom/qcom_soc_wdt.c, qcom_wdt_core.c.
use crate::{
    Error, Fault, Invalid, Limits, Result, Snapshot,
    regs::{
        EN, UNMASKED_INT_EN, WDT_HZ, WDT0_BARK_TIME, WDT0_BITE_TIME, WDT0_EN, WDT0_RST, WDT0_STS,
    },
    wire::threshold,
};
use core::time::Duration;
use hw::{
    Barrier, Diag, Fence, Mmio, Reg,
    lifecycle::enter,
    time::{ms, s},
};
/// Hardware deadlines and host refresh cadence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Interval between service attempts.
    pub pet: Duration,
    /// Time until warning.
    pub bark: Duration,
    /// Time from warning to reset.
    pub grace: Duration,
    /// Immediate restart delay.
    pub restart: Duration,
    /// Extra time for panic diagnostics.
    pub panic_margin: Duration,
}

impl Timeouts {
    /// linux: drivers/soc/qcom/Kconfig, qcom_wdt_init,
    /// qcom_wdt_trigger_bite and qcom_wdt_reset_on_oops.
    pub const LINUX: Self = Self {
        pet: ms(9360),
        bark: s(11),
        grace: s(3),
        restart: ms(1),
        panic_margin: s(10),
    };
}
/// System suspend policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Suspend {
    /// Disable counting and reprogram after sleep.
    Pause,
    /// Keep counting and route bark as a wake interrupt.
    Wake,
    /// Let bark wake a CPU from idle, but stop counting over system
    /// sleep. linux: qcom_wdt_pet_suspend with wakeup_irq_enable.
    WakePause,
}

/// Explicit action after a verified warning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Leave reset pending.
    Report,
    /// Reload to acknowledge the level.
    Refresh,
    /// Request an immediate reset.
    Restart,
}

/// APSS watchdog configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Input clock in Hz.
    pub hz: u32,
    /// Sleep policy.
    pub suspend: Suspend,
    /// Timing limits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Qualcomm APSS watchdog settings.
    pub const APSS: Self = Self {
        hz: WDT_HZ,
        suspend: Suspend::Pause,
        timeouts: Timeouts::LINUX,
    };
    /// `qcom,wdt@17600000` of SM8850. linux: configs/canoe_perf.bzl sets
    /// CONFIG_QCOM_WATCHDOG_WAKEUP_ENABLE and the timing of [`Self::APSS`].
    pub const SM8850: Self = Self {
        suspend: Suspend::WakePause,
        ..Self::APSS
    };
    /// Check all service and reset deadlines before touching hardware.
    pub fn limits(self) -> Result<Limits> {
        let t = self.timeouts;
        let limits = Limits::new(self.hz, t.bark, t.grace)?;
        let pet = threshold(t.pet, self.hz).ok_or(Invalid::Timing)?;
        if pet >= limits.bark || threshold(t.restart, self.hz).is_none() {
            return Err(Invalid::Timing.into());
        }
        Ok(limits)
    }
    const fn control(self) -> u32 {
        match self.suspend {
            Suspend::Pause => EN,
            Suspend::Wake | Suspend::WakePause => EN | UNMASKED_INT_EN,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware changes.
    New,
    /// Updating thresholds or recovering.
    Changing,
    /// Periodic refresh expected.
    Armed,
    /// Suspended per configuration.
    Sleeping,
    /// Final countdown without periodic refresh.
    Restart,
    /// Watchdog disabled.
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
    Error::live(m.read(r))
}

#[inline]
fn write(m: &impl Mmio, b: &(impl Barrier + ?Sized), r: Reg<u32>, value: u32) {
    m.write(r, value);
    b.fence(Fence::Full);
}
/// How often a register is read until it has what was written. The timer runs from a clock of
/// 32 kHz, and nothing says that a write from the bus is there at once. Linux and the vendor never
/// read back, so neither gives a delay. A read takes about 100 ns or more: several ticks.
const LATCH: usize = 4096;

/// Write, and see that it was taken: another owner may hold the timer locked.
fn set(m: &impl Mmio, b: &(impl Barrier + ?Sized), r: Reg<u32>, value: u32) -> Result<()> {
    write(m, b, r, value);
    for _ in 0..LATCH {
        if read(m, r)? == value {
            return Ok(());
        }
    }
    Err(Fault::Readback(r.offset).into())
}
fn snapshot(m: &impl Mmio) -> Result<Snapshot> {
    let control = read(m, WDT0_EN)?;
    let limits = Limits {
        bark: read(m, WDT0_BARK_TIME)?,
        bite: read(m, WDT0_BITE_TIME)?,
    };
    Ok(Snapshot {
        control,
        status: read(m, WDT0_STS)?,
        limits,
    })
}
/// Read-only warning top half. Mask the interrupt until serviced.
#[derive(Debug, Clone, Copy)]
pub struct IrqHandle<M> {
    m: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture an active bark without acknowledging or feeding it.
    pub fn take_irq(&self) -> Result<Option<Snapshot>> {
        let sample = snapshot(&self.m)?;
        Ok(sample.barking().then_some(sample))
    }
}
/// Owner of one hardware watchdog.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    state: State,
    detected: Option<Snapshot>,
}
impl<M: Mmio> Controller<M> {
    /// Validate the supplied timing. No I/O.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        cfg.limits()?;
        Ok(Self {
            m,
            cfg,
            state: State::New,
            detected: None,
        })
    }
    /// Handoff snapshot.
    pub const fn detected(&self) -> Option<Snapshot> {
        self.detected
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last requested timing and suspend policy.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Read-only handle for a separate interrupt context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle { m: self.m.clone() }
    }
    /// Sample thresholds, boot status and counter.
    pub fn snapshot(&self) -> Result<Snapshot> {
        snapshot(&self.m)
    }
    /// Preserve unrelated control bits.
    fn control(&self, b: &(impl Barrier + ?Sized), value: u32) -> Result<()> {
        let old = read(&self.m, WDT0_EN)?;
        set(&self.m, b, WDT0_EN, (old & !(EN | UNMASKED_INT_EN)) | value)
    }
    fn reload(&self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        write(&self.m, b, WDT0_RST, 1);
        if read(&self.m, WDT0_EN)? & EN == 0 {
            return Err(Fault::Disabled.into());
        }
        Ok(())
    }
    /// Reprogram while stopped, with a full barrier after each write.
    /// linux: qcom_wdt_start, qcom_wdt_init.
    fn arm(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        limits: Limits,
        control: u32,
        state: State,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        self.control(h, 0)?;
        write(&self.m, h, WDT0_RST, 1);
        set(&self.m, h, WDT0_BARK_TIME, limits.bark)?;
        set(&self.m, h, WDT0_BITE_TIME, limits.bite)?;
        self.control(h, control)?;
        self.reload(h)?;
        enter(h, &mut self.state, state);
        Ok(())
    }
    /// Adopt a matching active watchdog by refreshing it. Otherwise
    /// install the requested thresholds and enable the watchdog.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Snapshot> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let limits = self.cfg.limits()?;
        let snapshot = self.snapshot()?;
        self.detected = Some(snapshot);
        if snapshot.limits == limits
            && snapshot.control & (EN | UNMASKED_INT_EN) == self.cfg.control()
        {
            enter(h, &mut self.state, State::Changing);
            self.reload(h)?;
            enter(h, &mut self.state, State::Armed);
        } else {
            self.arm(h, limits, self.cfg.control(), State::Armed)?;
        }
        Ok(snapshot)
    }
    /// Change thresholds and wake policy, resetting the service period.
    pub fn configure(&mut self, h: &(impl Barrier + Diag + ?Sized), cfg: Config) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        self.arm(h, cfg.limits()?, cfg.control(), State::Armed)?;
        self.cfg = cfg;
        Ok(())
    }
    /// Refresh and acknowledge any pending warning.
    #[inline]
    pub fn ping(&mut self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.state != State::Armed {
            return Err(Invalid::State.into());
        }
        self.reload(b)
    }
    /// Check that a captured warning still applies and take the requested
    /// action. A concurrent refresh or threshold change invalidates it.
    pub fn on_irq(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        irq: Snapshot,
        action: Action,
    ) -> Result<bool> {
        if !matches!(self.state, State::Armed | State::Sleeping) || !irq.barking() {
            return Ok(false);
        }
        let now = self.snapshot()?;
        if !now.barking() || now.limits != irq.limits || now.elapsed() < irq.elapsed() {
            return Ok(false);
        }
        match action {
            Action::Report => {}
            Action::Refresh => self.reload(h)?,
            Action::Restart => {
                self.restart(h)?;
            }
        }
        Ok(true)
    }
    /// linux: qcom_wdt_suspend. Refresh first, then optionally stop counting.
    pub fn suspend(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.ping(h)?;
        if self.cfg.suspend != Suspend::Wake {
            enter(h, &mut self.state, State::Changing);
            self.control(h, 0)?;
        }
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }
    /// Reinstall lost thresholds or acknowledge the wake-capable watchdog.
    /// linux: qcom_wdt_resume.
    pub fn resume(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        let limits = self.cfg.limits()?;
        let sample = self.snapshot()?;
        if sample.control & (EN | UNMASKED_INT_EN) == self.cfg.control() && sample.limits == limits
        {
            self.reload(h)?;
            enter(h, &mut self.state, State::Armed);
            Ok(())
        } else {
            self.arm(h, limits, self.cfg.control(), State::Armed)
        }
    }
    fn reset_after(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        delay: Duration,
    ) -> Result<Duration> {
        let ticks = threshold(delay, self.cfg.hz).ok_or(Invalid::Timing)?;
        self.arm(
            h,
            Limits {
                bark: ticks,
                bite: ticks,
            },
            EN,
            State::Restart,
        )?;
        watchdog::duration(ticks, self.cfg.hz).ok_or_else(|| Invalid::Timing.into())
    }
    /// Arm the short hardware reset path. Returns the effective interval
    /// for the caller's fallback timer. linux: qcom_wdt_trigger_bite.
    pub fn restart(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Duration> {
        self.reset_after(h, self.cfg.timeouts.restart)
    }
    /// Allow diagnostics until the requested panic timeout plus margin.
    /// A zero timeout disables this APSS watchdog.
    /// linux: qcom_wdt_panic_handler, qcom_wdt_reset_on_oops.
    pub fn panic_timeout(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        timeout: Duration,
    ) -> Result<Option<Duration>> {
        if timeout.is_zero() {
            self.stop(h)?;
            return Ok(None);
        }
        self.reset_after(h, timeout.saturating_add(self.cfg.timeouts.panic_margin))
            .map(Some)
    }
    /// Disable the APSS timer. Retry after a partial configuration.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Stopped {
            enter(h, &mut self.state, State::Changing);
            self.control(h, 0)?;
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }
}
impl<M: Mmio> watchdog::Watchdog for Controller<M> {
    type Error = Error;
    fn ping(&mut self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        Self::ping(self, b)
    }
}
