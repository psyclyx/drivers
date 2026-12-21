//! Free-running source and comparator ownership.
//! linux: drivers/clocksource/exynos_mct_v3.c.
use crate::{
    Error, Fault, Invalid, Mode, Rate, Result, Wait,
    regs::{
        DEFAULT_CLK_DIV, DEFAULT_RTC_CLK_RATE, EXYNOS_MCT_CNT_L, EXYNOS_MCT_CNT_U,
        EXYNOS_MCT_COMP_ENABLE, EXYNOS_MCT_COMP_MODE, EXYNOS_MCT_COMP_PERIOD,
        EXYNOS_MCT_COMPENSATE_VALUE, EXYNOS_MCT_INT_CSTAT, EXYNOS_MCT_INT_ENB, EXYNOS_MCT_MCT_CFG,
        EXYNOS_MCT_MCT_FRC_ENABLE, EXYNOS_MCT_MCT_INCR_RTCCLK, EXYNOS_MCT_VER, MCT_DIV_REQ_BIT,
        MCT_NR_COMPS, STRIDE,
    },
    wire,
};
use hw::{
    Bound, Diag, Field, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Clock-domain crossing bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Comparator enable.
    pub enable: Bound,
    /// Comparator disable.
    pub disable: Bound,
}

impl Timeouts {
    /// exynos_mct_comp_wait budgets approximately a millisecond.
    pub const LINUX: Self = Self {
        enable: Bound::new(ms(1), us(1)),
        disable: Bound::new(ms(1), us(1)),
    };
}
/// Resources supplied by the clock and device managers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Input frequency.
    pub fin_hz: u32,
    /// RTC frequency.
    pub rtc_hz: u32,
    /// Divider from one to 256.
    pub div: u16,
    /// Accessible bytes in the MMIO mapping.
    pub span: usize,
    /// Bit i grants comparator i.
    pub owned: u16,
    /// Clock crossing bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// linux: defaults from exynos_timer_resources.
    pub const fn v3(fin_hz: u32, span: usize, owned: u16) -> Self {
        Self {
            fin_hz,
            rtc_hz: DEFAULT_RTC_CLK_RATE,
            div: DEFAULT_CLK_DIV,
            span,
            owned,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Global clock settings at handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// IP version register.
    pub version: u32,
    /// Source already running.
    pub active: bool,
    /// Encoded divider minus one.
    pub divider: u8,
    /// RTC increment.
    pub increment: u32,
    /// RTC fractional correction.
    pub compensate: u32,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Mapped but untouched.
    New,
    /// Programming or shutting down.
    Changing,
    /// Source available.
    Running,
    /// Comparators disabled for sleep.
    Suspended,
    /// Original clock settings restored.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Running => Running,
        Suspended => Stopped,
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

fn set(m: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    m.write(r, value);
    if read(m, r)? != value {
        return Err(Fault::Readback(r.offset).into());
    }
    Ok(())
}
fn start_source(m: &impl Mmio, cfg: u32, incr: u32, compensate: u32) -> Result<()> {
    set(m, EXYNOS_MCT_MCT_INCR_RTCCLK, incr)?;
    set(m, EXYNOS_MCT_COMPENSATE_VALUE, compensate)?;
    m.write(EXYNOS_MCT_MCT_CFG, cfg);
    set(m, EXYNOS_MCT_MCT_FRC_ENABLE, 1)
}
/// Free-running clocksource. Both halves may legitimately read all ones.
#[derive(Clone, Copy)]
pub struct Counter<M> {
    m: M,
    hz: u32,
}
impl<M: Mmio> Counter<M> {
    /// Frequency after division.
    pub const fn hz(&self) -> u32 {
        self.hz
    }
    #[inline]
    fn live(&self) -> Result<()> {
        if read(&self.m, EXYNOS_MCT_MCT_FRC_ENABLE)? & 1 == 0 {
            return Err(Fault::Stopped.into());
        }
        Ok(())
    }
    /// linux: exynos_read_count_32. The low half wraps naturally.
    #[inline]
    pub fn low(&self) -> Result<u32> {
        let count = self.m.read(EXYNOS_MCT_CNT_L);
        self.live()?;
        Ok(count)
    }
    /// Read around a possible low-word rollover. At most one rollover
    /// can occur within the two samples of a functioning counter.
    #[inline]
    pub fn count(&self) -> Result<u64> {
        let hi = self.m.read(EXYNOS_MCT_CNT_U);
        let mut lo = self.m.read(EXYNOS_MCT_CNT_L);
        let upper = self.m.read(EXYNOS_MCT_CNT_U);
        if hi != upper {
            lo = self.m.read(EXYNOS_MCT_CNT_L);
            if self.m.read(EXYNOS_MCT_CNT_U) != upper {
                self.live()?;
                return Err(Fault::Unstable.into());
            }
        }
        self.live()?;
        Ok(u64::from(upper) << 32 | u64::from(lo))
    }
    /// Nanoseconds since counter zero, saturating.
    #[inline]
    pub fn now_ns(&self) -> Result<u64> {
        Ok(hw::time::ticks_to_ns(self.count()?, self.hz))
    }
}
/// Source and per-CPU event resources.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    rate: Rate,
    detected: Option<Detected>,
    state: State,
}
/// At most one mutable owner of each comparator. Unassigned slots are empty.
pub type Comparators<'a, M> = [Option<Comparator<'a, M>>; MCT_NR_COMPS];
impl<M: Mmio> Controller<M> {
    /// Validate the complete aperture and timing before I/O.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if wire::required_span(cfg.owned).is_none_or(|bytes| bytes > cfg.span) {
            return Err(Invalid::Mapping.into());
        }
        let rate = Rate::new(cfg.fin_hz, cfg.rtc_hz, cfg.div)?;
        Ok(Self {
            m,
            cfg,
            rate,
            detected: None,
            state: State::New,
        })
    }
    /// Global state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Calculated clock settings.
    pub const fn rate(&self) -> Rate {
        self.rate
    }
    /// Original source.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Clocksource reader, valid while running. Leave it unregistered
    /// on systems using MCT only for clock events.
    pub fn counter(&self) -> Result<Counter<M>>
    where
        M: Clone,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(Counter {
            m: self.m.clone(),
            hz: self.rate.hz,
        })
    }
    fn lend(&self, index: usize) -> Option<Comparator<'_, M>> {
        (self.cfg.owned & (1 << index) != 0).then_some(Comparator {
            m: &self.m,
            number: index as u8,
            rate: self.rate,
            timeouts: self.cfg.timeouts,
        })
    }
    /// Partition event timers across execution contexts until the next
    /// clock transition. This is the only route to a comparator owner.
    pub fn comparators(&mut self) -> Result<Comparators<'_, M>> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(core::array::from_fn(|index| self.lend(index)))
    }
    async fn quiesce(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        for i in 0..MCT_NR_COMPS {
            if let Some(mut event) = self.lend(i) {
                event.shutdown(h).await?;
            }
        }
        Ok(())
    }
    async fn run(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        enter(h, &mut self.state, State::Changing);
        start_source(
            &self.m,
            self.rate.cfg,
            self.rate.incr,
            u32::from(self.rate.compensate),
        )?;
        self.quiesce(h).await?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Install the divider, RTC correction and continuous counter. Stop
    /// and acknowledge only the assigned event channels.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let boot = Detected {
            version: read(&self.m, EXYNOS_MCT_VER)?,
            active: read(&self.m, EXYNOS_MCT_MCT_FRC_ENABLE)? & 1 != 0,
            divider: read(&self.m, EXYNOS_MCT_MCT_CFG)? as u8,
            increment: read(&self.m, EXYNOS_MCT_MCT_INCR_RTCCLK)?,
            compensate: read(&self.m, EXYNOS_MCT_COMPENSATE_VALUE)?,
        };
        self.detected = Some(boot);
        self.run(h).await?;
        Ok(boot)
    }
    /// Stop events but keep the clocksource active.
    pub async fn suspend(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        self.quiesce(h).await?;
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    /// Reinstall clocksource settings, leaving events disarmed.
    pub async fn resume(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.run(h).await
    }
    /// Stop the assigned comparators and restore handoff clock settings.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        let saved = self.detected.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Changing);
        self.quiesce(h).await?;
        let cfg = (1 << MCT_DIV_REQ_BIT) | u32::from(saved.divider);
        start_source(&self.m, cfg, saved.increment, saved.compensate)?;
        if !saved.active {
            set(&self.m, EXYNOS_MCT_MCT_FRC_ENABLE, 0)?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
#[inline]
const fn at(r: Reg<u32>, n: u8) -> Reg<u32> {
    r.at(n as usize, STRIDE)
}
/// IRQ acknowledgement for one CPU.
#[derive(Clone, Copy)]
pub struct IrqHandle<M> {
    m: M,
    number: u8,
}
impl<M: Mmio> IrqHandle<M> {
    /// Clear only an asserted interrupt and return its comparator number.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<u8>> {
        let r = at(EXYNOS_MCT_INT_CSTAT, self.number);
        if read(&self.m, r)? & 1 == 0 {
            return Ok(None);
        }
        self.m.write(r, 1);
        read(&self.m, at(EXYNOS_MCT_INT_ENB, self.number))?;
        Ok(Some(self.number))
    }
}
/// Exclusive owner of a clock event comparator.
pub struct Comparator<'a, M> {
    m: &'a M,
    number: u8,
    rate: Rate,
    timeouts: Timeouts,
}
impl<'a, M: Mmio> Comparator<'a, M> {
    /// Hardware index. The IRQ affinity is assigned by the caller.
    pub const fn number(&self) -> u8 {
        self.number
    }
    /// Separate IRQ entry point.
    pub fn irq_handle(&self) -> IrqHandle<&'a M> {
        IrqHandle {
            m: self.m,
            number: self.number,
        }
    }
    /// Read the domain-crossed enable state.
    pub fn enabled(&self) -> Result<bool> {
        Ok(read(self.m, at(EXYNOS_MCT_COMP_ENABLE, self.number))? & 1 != 0)
    }
    async fn enable(&self, h: &(impl Sleep + Diag + ?Sized), on: bool) -> Result<()> {
        let r = at(EXYNOS_MCT_COMP_ENABLE, self.number);
        let (what, bound) = if on {
            (Wait::Enable(self.number), self.timeouts.enable)
        } else {
            (Wait::Disable(self.number), self.timeouts.disable)
        };
        self.m.write(r, u32::from(on));
        wait::bit(h, what, self.m, r, Field::<u32>::bit(0), on, bound).await?;
        Ok(())
    }
    /// Disable, leave circular mode, mask the IRQ and clear any pending tick.
    /// linux: exynos_mct_comp_stop.
    pub async fn shutdown(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.enable(h, false).await?;
        set(self.m, at(EXYNOS_MCT_COMP_MODE, self.number), 0)?;
        set(self.m, at(EXYNOS_MCT_INT_ENB, self.number), 0)?;
        self.m.write(at(EXYNOS_MCT_INT_CSTAT, self.number), 1);
        read(self.m, at(EXYNOS_MCT_COMP_ENABLE, self.number))?;
        Ok(())
    }
    /// Replace the event in cycles. Validate before cancelling a live timer.
    /// linux: exynos_mct_comp_start.
    pub async fn arm(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        cycles: u32,
        mode: Mode,
    ) -> Result<()> {
        wire::period(cycles)?;
        self.shutdown(h).await?;
        let i = self.number;
        if mode == Mode::Periodic {
            set(self.m, at(EXYNOS_MCT_COMP_MODE, i), 1)?;
        }
        set(self.m, at(EXYNOS_MCT_COMP_PERIOD, i), cycles)?;
        set(self.m, at(EXYNOS_MCT_INT_ENB, i), 1)?;
        self.enable(h, true).await
    }
    /// One-shot relative to the enable command, rounded up to whole cycles.
    pub async fn set_next_event_ns(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        ns: u64,
    ) -> Result<()> {
        self.arm(h, self.rate.cycles(ns)?, Mode::Once).await
    }
    /// Start a periodic tick.
    pub async fn set_periodic(&mut self, h: &(impl Sleep + Diag + ?Sized), hz: u32) -> Result<()> {
        self.arm(h, self.rate.periodic(hz)?, Mode::Periodic).await
    }
    /// First one-shot event after resuming at a given tick frequency.
    pub async fn resume(&mut self, h: &(impl Sleep + Diag + ?Sized), hz: u32) -> Result<()> {
        self.arm(h, self.rate.periodic(hz)?, Mode::Once).await
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::{Config, Controller, Mode};
    use std::println;
    #[test]
    fn futures() {
        let h = hw::NopHal::new();
        let mut c =
            Controller::new(hw::testing::ZeroMmio, Config::v3(24_000_000, 0x800, 1)).unwrap();
        {
            let f = c.start(&h);
            hw::testing::assert_send(&f);
            println!("start {}", size_of_val(&f));
        }
        {
            let f = c.suspend(&h);
            hw::testing::assert_send(&f);
            println!("suspend {}", size_of_val(&f));
        }
        {
            let f = c.resume(&h);
            hw::testing::assert_send(&f);
            println!("resume {}", size_of_val(&f));
        }
        {
            let f = c.stop(&h);
            hw::testing::assert_send(&f);
            println!("stop {}", size_of_val(&f));
        }
        let mut event = c.lend(0).unwrap();
        {
            let f = event.arm(&h, 100, Mode::Periodic);
            hw::testing::assert_send(&f);
            println!("arm {}", size_of_val(&f));
        }
        {
            let f = event.shutdown(&h);
            hw::testing::assert_send(&f);
            println!("shutdown {}", size_of_val(&f));
        }
    }
}
