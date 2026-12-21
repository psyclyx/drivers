//! BIMC hardware sampling and interrupt ordering.
use crate::{
    Config, Decision, Error, Fault, Governor, Invalid, Plan, Result, Sample, Zones,
    regs::{
        ENABLE_MASK, GLB_INT_CLR, GLB_INT_EN, MON_CLEAR_ALL_BIT, MON_CLEAR_BIT, MON_INT_CLR,
        MON_INT_EN, MON_INT_STATUS, MON_MASK, MON_MATCH, MON2_CLEAR, MON2_EN, MON2_INT_STATUS_MASK,
        MON2_INT_STATUS_SHIFT, MON2_SW, MON2_THRES_HI, MON2_THRES_LO, MON2_THRES_MED,
        MON2_ZONE_ACTIONS, MON2_ZONE_CNT, MON2_ZONE_CNT_THRES, MON2_ZONE_MAX, THROTTLE_MASK,
        THROTTLE_SHIFT, ZONE_ACTIONS,
    },
    window::{highest, peak},
};
use hw::{Barrier, Diag, Fence, Mmio, lifecycle::enter, mmio::Reg};
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
fn update(m: &impl Mmio, r: Reg<u32>, mask: u32, bits: u32) -> Result<()> {
    let old = read(m, r)?;
    m.write(r, (old & !mask) | (bits & mask));
    Ok(())
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No register accesses.
    Attached,
    /// Updating registers.
    Changing,
    /// Sampling.
    Running,
    /// Monitor and interrupts masked.
    Suspended,
    /// Counters cleared.
    Stopped,
    /// Stop before reuse.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Changing => Configured,
        Running => Running,
        Suspended => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Captured zone crossings with the local sources masked.
#[derive(Debug, PartialEq, Eq)]
#[must_use]
pub struct Irq {
    events: u8,
    port: u8,
}
impl Irq {
    fn consume(self) -> u8 {
        self.events
    }
    /// Unshifted four-bit zone mask.
    pub const fn events(&self) -> u8 {
        self.events
    }
}
/// Local interrupt register view.
#[derive(Clone)]
pub struct IrqHandle<M> {
    m: M,
    port: u8,
}
#[inline]
fn pending(m: &impl Mmio) -> Result<u8> {
    Ok(((read(m, MON_INT_STATUS)? & MON2_INT_STATUS_MASK) >> MON2_INT_STATUS_SHIFT) as u8)
}
impl<M: Mmio> IrqHandle<M> {
    /// Claim by masking the monitor. Final clear follows counter drain.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let events = pending(&self.m)?;
        if events == 0 {
            return Ok(None);
        }
        let en = read(&self.m, MON_INT_EN)?;
        if en & MON2_INT_STATUS_MASK == 0 {
            return Ok(None);
        }
        self.m.write(MON_INT_EN, en & !MON2_INT_STATUS_MASK);
        if read(&self.m, MON_INT_EN)? & MON2_INT_STATUS_MASK != 0 {
            return Err(Error::Device(Fault::Readback(en)));
        }
        Ok(Some(Irq {
            events,
            port: self.port,
        }))
    }
}
/// One monitor and its slot in a shared global interrupt bank.
pub struct Controller<M> {
    m: M,
    global: M,
    cfg: Config,
    state: State,
    plan: Option<Plan>,
}
impl<M: Mmio> Controller<M> {
    /// Bind local and global windows. No effects until start.
    pub const fn new(m: M, global: M, cfg: Config) -> Self {
        Self {
            m,
            global,
            cfg,
            state: State::Attached,
            plan: None,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Programmed configuration.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Separate view for the IRQ handler.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            m: self.m.clone(),
            port: self.cfg.port,
        }
    }
    fn active(&self) -> Result<Plan> {
        self.plan
            .filter(|_| self.state == State::Running)
            .ok_or(Error::Invalid(Invalid::State))
    }
    fn transition<T>(
        &mut self,
        h: &(impl Diag + ?Sized),
        target: State,
        op: impl FnOnce(&mut Self) -> Result<T>,
    ) -> Result<T> {
        enter(h, &mut self.state, State::Changing);
        let r = op(self);
        enter(
            h,
            &mut self.state,
            if r.is_ok() { target } else { State::Failed },
        );
        r
    }
    // linux: mon_disable, mon_enable.
    fn enable(&self, b: &impl Barrier, enabled: bool) -> Result<()> {
        let bits = (u32::from(self.cfg.throttle) << THROTTLE_SHIFT) | u32::from(enabled);
        self.m.write(MON2_EN, bits);
        b.fence(Fence::Full);
        let got = read(&self.m, MON2_EN)?;
        if got & ((THROTTLE_MASK << THROTTLE_SHIFT) | ENABLE_MASK) != bits {
            return Err(Error::Device(Fault::Readback(got)));
        }
        Ok(())
    }
    fn local(&self, b: &impl Barrier, enabled: bool) -> Result<()> {
        update(
            &self.m,
            MON_INT_EN,
            MON2_INT_STATUS_MASK,
            if enabled { MON2_INT_STATUS_MASK } else { 0 },
        )?;
        b.fence(Fence::Full);
        Ok(())
    }
    fn interrupts(&self, b: &impl Barrier, enabled: bool) -> Result<()> {
        let bit = 1 << self.cfg.port;
        update(&self.global, GLB_INT_EN, bit, if enabled { bit } else { 0 })?;
        self.local(b, enabled)
    }
    // linux: mon_irq_clear and mon_glb_irq_clear. These may cross a page.
    fn ack(&self, b: &impl Barrier) {
        self.m.write(MON_INT_CLR, MON2_INT_STATUS_MASK);
        b.fence(Fence::Full);
        self.global.write(GLB_INT_CLR, 1 << self.cfg.port);
        b.fence(Fence::Full);
    }
    fn clear(&self, b: &impl Barrier, all: bool) {
        self.m.write(
            MON2_CLEAR,
            if all {
                MON_CLEAR_ALL_BIT
            } else {
                MON_CLEAR_BIT
            },
        );
        b.fence(Fence::Full);
    }
    fn program(&self, p: Plan) {
        self.m.write(MON2_SW, p.ticks);
        self.m.write(MON2_THRES_HI, p.high);
        self.m.write(MON2_THRES_MED, p.medium);
        self.m.write(MON2_THRES_LO, p.low);
        self.m.write(MON2_ZONE_CNT_THRES, p.counts);
        self.m.write(MON2_ZONE_ACTIONS, ZONE_ACTIONS);
        self.m.write(MON_MASK, self.cfg.mask);
        self.m.write(MON_MATCH, self.cfg.matching);
    }
    fn arm(&self, b: &impl Barrier, p: Plan, first: bool) -> Result<()> {
        self.enable(b, false)?;
        self.clear(b, false);
        self.program(p);
        self.ack(b);
        if first {
            self.interrupts(b, true)?;
        } else {
            self.local(b, true)?;
        }
        self.enable(b, true)
    }
    /// linux: __start_bw_hwmon. Validate field widths before touching hardware.
    pub fn start(&mut self, h: &(impl Diag + Barrier), zones: Zones) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        let p = self.cfg.plan(zones)?;
        self.transition(h, State::Running, |this| {
            this.arm(h, p, true)?;
            this.plan = Some(p);
            Ok(())
        })
    }
    /// Restart sampling at different thresholds, discarding partial data.
    pub fn configure(&mut self, h: &(impl Diag + Barrier), zones: Zones) -> Result<()> {
        self.active()?;
        let p = self.cfg.plan(zones)?;
        self.transition(h, State::Running, |this| {
            this.arm(h, p, false)?;
            this.plan = Some(p);
            Ok(())
        })
    }
    /// Apply a new throttle setting without changing the window.
    pub fn throttle(&mut self, h: &(impl Diag + Barrier), adjustment: u8) -> Result<()> {
        self.active()?;
        if u32::from(adjustment) > THROTTLE_MASK {
            return Err(Error::Invalid(Invalid::Config));
        }
        self.transition(h, State::Running, |this| {
            this.cfg.throttle = adjustment;
            this.enable(h, true)
        })
    }
    // linux: get_zone, get_zone_count, mon_get_zone_stats.
    fn measure(&self, latched: u8, p: Plan) -> Result<Sample> {
        let events = latched | pending(&self.m)?;
        // All four counters may saturate. The following peak read detects removal.
        let counts = self.m.read(MON2_ZONE_CNT);
        let zone = highest(events, counts);
        let raw = self.m.read(MON2_ZONE_MAX.at(zone as usize, 4));
        // Byte-granularity peak counters can legitimately read all ones.
        if raw == u32::MAX {
            read(&self.m, MON2_SW)?;
        }
        if raw > u32::MAX / self.cfg.unit {
            return Err(Error::Device(Fault::Count(raw)));
        }
        let peak_bytes = peak(raw, self.cfg.unit);
        Ok(Sample {
            events,
            counts: counts.to_le_bytes(),
            zone,
            peak_bytes,
            peak_bytes_per_second: peak_bytes * u64::from(self.cfg.timer_hz) / u64::from(p.ticks),
        })
    }
    fn drain(&mut self, h: &(impl Diag + Barrier), latched: u8) -> Result<Sample> {
        let p = self.active()?;
        self.transition(h, State::Running, |this| {
            this.enable(h, false)?;
            let sample = this.measure(latched, p)?;
            this.clear(h, false);
            this.ack(h);
            if latched != 0 {
                this.local(h, true)?;
            }
            this.enable(h, true)?;
            Ok(sample)
        })
    }
    /// Capture a polled snapshot and begin a new window.
    pub fn poll(&mut self, h: &(impl Diag + Barrier)) -> Result<Sample> {
        self.drain(h, 0)
    }
    /// Include crossings latched between interrupt delivery and freezing.
    pub fn on_irq(&mut self, h: &(impl Diag + Barrier), irq: Irq) -> Result<Sample> {
        if irq.port != self.cfg.port {
            return Err(Error::Invalid(Invalid::Port));
        }
        self.drain(h, irq.consume())
    }
    /// Freeze one polled or interrupted window. Compute the next limits
    /// before re-enabling sampling, without a blind second clear. On
    /// success discard the IRQ and issue [Governor::flush] in the worker.
    /// If a vote is pending, finish it and retry with the same IRQ.
    /// linux: __bw_hwmon_hw_sample_end, get_bw_and_set_irq, __set_hw_events.
    pub fn regulate(
        &mut self,
        h: &(impl Diag + Barrier),
        g: &mut Governor<'_>,
        irq: Option<&Irq>,
    ) -> Result<Decision> {
        let current = self.active()?;
        if g.pending().is_some() {
            return Err(Invalid::Pending.into());
        }
        if irq.is_some_and(|i| i.port != self.cfg.port) {
            return Err(Invalid::Port.into());
        }
        if self.cfg.plan(g.zones(self.cfg)?)? != current {
            return Err(Invalid::Tuning.into());
        }
        self.transition(h, State::Running, |this| {
            this.enable(h, false)?;
            let sample = this.measure(irq.map_or(0, Irq::events), current)?;
            let (next, decision) = g.stage(sample.peak_bytes);
            let plan = this.cfg.plan(next.zones(this.cfg)?)?;
            this.clear(h, false);
            this.ack(h);
            this.program(plan);
            if irq.is_some() {
                this.local(h, true)?;
            }
            this.enable(h, true)?;
            this.plan = Some(plan);
            *g = next;
            Ok(decision)
        })
    }
    fn quiesce(&mut self, h: &(impl Diag + Barrier), stop: bool) -> Result<()> {
        let target = if stop {
            State::Stopped
        } else {
            State::Suspended
        };
        self.transition(h, target, |this| {
            this.interrupts(h, false)?;
            this.enable(h, false)?;
            if stop {
                this.clear(h, true);
                this.plan = None;
            }
            this.ack(h);
            Ok(())
        })
    }
    /// Pause sampling until resume.
    pub fn suspend(&mut self, h: &(impl Diag + Barrier)) -> Result<()> {
        self.active()?;
        self.quiesce(h, false)
    }
    /// Restore the full window and filter after parent power loss.
    pub fn resume(&mut self, h: &(impl Diag + Barrier)) -> Result<()> {
        let p = self
            .plan
            .filter(|_| self.state == State::Suspended)
            .ok_or(Error::Invalid(Invalid::State))?;
        self.transition(h, State::Running, |this| this.arm(h, p, true))
    }
    /// Mask both interrupt levels and release the monitor.
    pub fn stop(&mut self, h: &(impl Diag + Barrier)) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.quiesce(h, true)
    }
}
