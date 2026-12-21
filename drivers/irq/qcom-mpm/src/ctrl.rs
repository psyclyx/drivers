//! Holi vMPM request RAM and late suspend.
//! linux: drivers/irqchip/qcom-mpm.c and drivers/soc/qcom/system_pm_rpm.c.
use crate::{
    Error, Invalid, Mask, Pin, Result, Settings, Trigger, Wait, Wake,
    regs::{
        IPC_TRIGGER, MPM_NOTIFY, MPM_REG_ENABLE, MPM_REG_FALLING_EDGE, MPM_REG_POLARITY,
        MPM_REG_RISING_EDGE, MPM_REG_STATUS, TIMER_HI, TIMER_LO, WORDS,
    },
};
use core::time::Duration;
use hw::{
    Barrier, Bound, Diag, Fence, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Request RAM synchronization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Posted word readback.
    pub word: Bound,
    /// Delay after the final matching read.
    pub settle: Duration,
}

impl Timeouts {
    /// linux: msm_mpm_write delays five microseconds after each read.
    /// Bound the vendor's otherwise open-ended wait at one millisecond.
    pub const LINUX: Self = Self {
        word: Bound::new(ms(1), us(5)),
        settle: us(5),
    };
}
/// MPM request protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Shared word waits.
    pub timeouts: Timeouts,
}

impl Config {
    /// Holi vMPM with three thirty-two-bit banks.
    pub const HOLI: Self = Self {
        timeouts: Timeouts::LINUX,
    };
}
/// Persistent request values saved at handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Input selection and enable.
    pub settings: Settings,
    /// Architectural compare register.
    pub deadline: u64,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No access yet.
    New,
    /// Request image available.
    Ready,
    /// Update or restoration in progress.
    Changing,
    /// Installing a deadline and clearing stale wake latches.
    Preparing,
    /// Deadline posted and old status cleared.
    Prepared,
    /// RPM has the request.
    Sleeping,
    /// Original image restored.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Ready => Running,
        Changing => Configured,
        Preparing => Configured,
        Prepared => Configured,
        Sleeping => Stopped,
        Stopped => Stopped,
    }
}
// All ones is legitimate in the deadline and individual masks. A
// whole bank cannot at once be set entirely to falling and high level.
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    let v = m.read(r);
    if v == u32::MAX
        && m.read(MPM_REG_FALLING_EDGE) == u32::MAX
        && m.read(MPM_REG_POLARITY) == u32::MAX
        && m.read(MPM_REG_FALLING_EDGE.at(1, 4)) == u32::MAX
        && m.read(MPM_REG_POLARITY.at(1, 4)) == u32::MAX
    {
        return Err(Error::Gone);
    }
    Ok(v)
}
fn mask(m: &impl Mmio, reg: Reg<u32>) -> Result<Mask> {
    let mut v = Mask::default();
    for (i, word) in v.0.iter_mut().enumerate() {
        *word = read(m, reg.at(i, 4))?;
    }
    Ok(v)
}
/// IRQ context for a rising-edge notification from RPM.
#[derive(Clone, Copy)]
pub struct IrqHandle<M> {
    m: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read enabled pending sources. The GIC owner acknowledges the
    /// parent line. The next sleep request clears vMPM status.
    #[inline]
    pub fn take_irq(&self) -> Result<Mask> {
        let enabled = mask(&self.m, MPM_REG_ENABLE)?;
        Ok(enabled.intersect(mask(&self.m, MPM_REG_STATUS)?))
    }
}
/// Owns the AP request image. Caller owns the RPM resource votes.
pub struct Controller<M> {
    m: M,
    ipc: M,
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    settings: Settings,
    outstanding: Option<(Reg<u32>, u32)>,
    settle: wait::Delay,
}
impl<M: Mmio> Controller<M> {
    /// Bind the request and notify windows. No I/O.
    pub fn new(m: M, ipc: M, cfg: Config) -> Self {
        Self {
            m,
            ipc,
            cfg,
            state: State::New,
            detected: None,
            settings: Settings::default(),
            outstanding: None,
            settle: wait::Delay::new(),
        }
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Settings last fully applied.
    pub const fn settings(&self) -> Settings {
        self.settings
    }
    /// Original firmware values.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Read-only wake interrupt entry point.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle { m: self.m.clone() }
    }
    /// Adopt the active mask without clearing firmware state.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<Detected> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let settings = Settings {
            enable: mask(&self.m, MPM_REG_ENABLE)?,
            rising: mask(&self.m, MPM_REG_RISING_EDGE)?,
            falling: mask(&self.m, MPM_REG_FALLING_EDGE)?,
            polarity: mask(&self.m, MPM_REG_POLARITY)?,
        };
        let lo = read(&self.m, TIMER_LO)?;
        let hi = read(&self.m, TIMER_HI)?;
        let boot = Detected {
            settings,
            deadline: u64::from(hi) << 32 | u64::from(lo),
        };
        self.detected = Some(boot);
        self.settings = settings;
        enter(h, &mut self.state, State::Ready);
        Ok(boot)
    }
    // vMPM accepts a single posted request word. If the waiter was
    // dropped before readback, finish it before replacing that word or
    // restoring any other bank. A definitive error permits restoration.
    async fn drain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.settle.finish(h).await;
        let Some((r, value)) = self.outstanding else {
            return Ok(());
        };
        let t = self.cfg.timeouts;
        let result = wait::until(h, Wait::Request(r.offset), t.word, || {
            match read(&self.m, r) {
                Ok(v) if v != value => {
                    self.settle.arm(h.now(), t.word.poll);
                    None
                }
                res => {
                    self.settle.arm(h.now(), t.settle);
                    Some(res)
                }
            }
        })
        .await;
        self.outstanding = None;
        result??;
        self.settle.finish(h).await;
        Ok(())
    }
    async fn write(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        r: Reg<u32>,
        value: u32,
    ) -> Result<()> {
        self.drain(h).await?;
        self.m.write(r, value);
        self.outstanding = Some((r, value));
        self.drain(h).await
    }
    // Mask a changing source before updating its polarity, and enable last.
    // linux: msm_mpm_enable_irq, msm_mpm_set_type.
    async fn apply(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        pin: Pin,
        next: Settings,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let old = self.settings;
        if old == next {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let i = pin.index();
        let enable = MPM_REG_ENABLE.at(i, 4);
        let mut current = old.enable.0[i];
        let changed = old.rising != next.rising
            || old.falling != next.falling
            || old.polarity != next.polarity;
        if changed && current & pin.group() != 0 {
            current &= !pin.group();
            self.write(h, enable, current).await?;
        }
        for (r, was, now) in [
            (MPM_REG_RISING_EDGE, old.rising, next.rising),
            (MPM_REG_FALLING_EDGE, old.falling, next.falling),
            (MPM_REG_POLARITY, old.polarity, next.polarity),
        ] {
            if was != now {
                self.write(h, r.at(i, 4), now.0[i]).await?;
            }
        }
        if current != next.enable.0[i] {
            self.write(h, enable, next.enable.0[i]).await?;
        }
        self.settings = next;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Update trigger and enable across the whole logical IRQ.
    pub async fn configure(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        pin: Pin,
        trigger: Trigger,
        enabled: bool,
    ) -> Result<()> {
        let mut next = self.settings;
        next.configure(pin, trigger, enabled);
        self.apply(h, pin, next).await
    }
    /// Set or clear the mask without reprogramming edge selection.
    pub async fn enable(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        pin: Pin,
        enabled: bool,
    ) -> Result<()> {
        let mut next = self.settings;
        next.set_enabled(pin, enabled);
        self.apply(h, pin, next).await
    }
    async fn deadline(&mut self, h: &(impl Sleep + Diag + ?Sized), value: u64) -> Result<()> {
        self.write(h, TIMER_LO, value as u32).await?;
        self.write(h, TIMER_HI, (value >> 32) as u32).await
    }
    /// Install the architectural timer compare value and clear stale wake
    /// status. This step can sleep. Pass `None` for no timer wake.
    pub async fn prepare(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        deadline: Option<u64>,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Ready | State::Preparing | State::Prepared
        ) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Preparing);
        self.deadline(h, deadline.unwrap_or(u64::MAX)).await?;
        for i in 0..WORDS {
            self.write(h, MPM_REG_STATUS.at(i, 4), 0).await?;
        }
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Notify RPM once the other sleep votes have been acknowledged.
    /// The IPC register is write-only. Order RAM before the doorbell.
    pub fn enter_sleep(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        read(&self.m, MPM_REG_ENABLE)?;
        h.fence(Fence::DmaWrite);
        self.ipc.write(IPC_TRIGGER, MPM_NOTIFY);
        h.fence(Fence::Full);
        enter(h, &mut self.state, State::Sleeping);
        Ok(())
    }
    /// Consume a snapshot from [`IrqHandle::take_irq`] after the parent
    /// IRQ. Include any other edges latched while the worker was queued.
    /// Retire the parent IRQ before handing a new request to RPM.
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), pending: Mask) -> Result<Wake> {
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        // Status sticks until the next request. If a captured bit is
        // absent it belongs to a previous sleep interval.
        let live = IrqHandle { m: &self.m }.take_irq()?;
        if pending.intersect(live) != pending {
            return Err(Invalid::Stale.into());
        }
        Ok(self.wake(h, live))
    }
    fn wake(&mut self, h: &(impl Diag + ?Sized), pending: Mask) -> Wake {
        enter(h, &mut self.state, State::Ready);
        self.settings.pending(pending)
    }
    /// Finish without a parent IRQ, including a cancelled preparation.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<Wake> {
        // Until IPC_TRIGGER is written, a partial deadline is invisible
        // to RPM. The next prepare always overwrites both halves.
        if matches!(self.state, State::Preparing | State::Prepared) {
            enter(h, &mut self.state, State::Ready);
            return Ok(self.settings.pending(Mask::default()));
        }
        if self.state != State::Sleeping {
            return Err(Invalid::State.into());
        }
        let pending = IrqHandle { m: &self.m }.take_irq()?;
        Ok(self.wake(h, pending))
    }
    /// Restore original settings after resume or a failed update. A failed
    /// restoration can be retried even if some banks have already changed.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        if self.state == State::Sleeping {
            return Err(Invalid::State.into());
        }
        let boot = self.detected.ok_or(Invalid::State)?;
        let s = boot.settings;
        enter(h, &mut self.state, State::Changing);
        for i in 0..WORDS {
            for (reg, value) in [
                (MPM_REG_ENABLE, 0),
                (MPM_REG_RISING_EDGE, s.rising.0[i]),
                (MPM_REG_FALLING_EDGE, s.falling.0[i]),
                (MPM_REG_POLARITY, s.polarity.0[i]),
                (MPM_REG_ENABLE, s.enable.0[i]),
            ] {
                self.write(h, reg.at(i, 4), value).await?;
            }
        }
        self.deadline(h, boot.deadline).await?;
        self.settings = s;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

impl<M: Mmio> rpm::sleep::Wake for Controller<M> {
    type Error = Error;
    type Event = Wake;
    fn ready(&self) -> bool {
        self.state == State::Ready
    }
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        compare: Option<u64>,
    ) -> Result<()> {
        Controller::prepare(self, h, compare).await
    }
    fn notify<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.enter_sleep(h)
    }
    fn resume<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Wake> {
        Controller::resume(self, h)
    }
}
