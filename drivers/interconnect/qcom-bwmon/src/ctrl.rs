//! BIMC hardware sampling and interrupt ordering.
use crate::{
    Config, Decision, Error, Fault, Governor, Invalid, Plan, Result, Sample, Zones,
    regs::{
        ENABLE_MASK, GLB_INT_CLR, GLB_INT_EN, Layout, MON_CLEAR_ALL_BIT, MON_CLEAR_BIT,
        THROTTLE_MASK, THROTTLE_SHIFT, V4, V5, ZONE_ACTIONS,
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
    at: &'static Layout,
}
#[inline]
fn pending(m: &impl Mmio, at: &Layout) -> Result<u8> {
    Ok(((read(m, at.status)? & at.events()) >> at.shift) as u8)
}
impl<M: Mmio> IrqHandle<M> {
    /// Claim by masking the monitor. Final clear follows counter drain.
    #[inline]
    pub fn take_irq(&self) -> Result<Option<Irq>> {
        let events = pending(&self.m, self.at)?;
        if events == 0 {
            return Ok(None);
        }
        let en = read(&self.m, self.at.irqs)?;
        if en & self.at.events() == 0 {
            return Ok(None);
        }
        self.m.write(self.at.irqs, en & !self.at.events());
        if read(&self.m, self.at.irqs)? & self.at.events() != 0 {
            return Err(Error::Device(Fault::Readback(en)));
        }
        Ok(Some(Irq {
            events,
            port: self.port,
        }))
    }
}
/// One monitor, and for version 4 its slot in a shared global interrupt bank.
pub struct Controller<M> {
    m: M,
    global: Option<M>,
    at: &'static Layout,
    cfg: Config,
    state: State,
    plan: Option<Plan>,
}
impl<M: Mmio> Controller<M> {
    /// Bind the local and global windows of a version 4 monitor. No effects
    /// until start.
    pub const fn new(m: M, global: M, cfg: Config) -> Self {
        Self {
            m,
            global: Some(global),
            at: &V4,
            cfg,
            state: State::Attached,
            plan: None,
        }
    }
    /// Bind a version 5 monitor, `qcom,bwmon5`. It has its own interrupt and
    /// no throttle: leave `port` and `throttle` at zero.
    pub const fn v5(m: M, cfg: Config) -> Self {
        Self {
            m,
            global: None,
            at: &V5,
            cfg,
            state: State::Attached,
            plan: None,
        }
    }
    // Field widths of this version, on top of those shared by all.
    fn plan(&self, zones: Zones) -> Result<Plan> {
        if !self.at.throttle && (self.cfg.throttle != 0 || self.cfg.port != 0) {
            return Err(Error::Invalid(Invalid::Config));
        }
        let p = self.cfg.plan(zones)?;
        if p.ticks > self.at.ticks {
            return Err(Error::Invalid(Invalid::Window));
        }
        Ok(p)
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
            at: self.at,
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
        self.m.write(self.at.enable, bits);
        b.fence(Fence::Full);
        let got = read(&self.m, self.at.enable)?;
        if got & ((THROTTLE_MASK << THROTTLE_SHIFT) | ENABLE_MASK) != bits {
            return Err(Error::Device(Fault::Readback(got)));
        }
        Ok(())
    }
    fn local(&self, b: &impl Barrier, enabled: bool) -> Result<()> {
        update(
            &self.m,
            self.at.irqs,
            self.at.events(),
            if enabled { self.at.events() } else { 0 },
        )?;
        b.fence(Fence::Full);
        Ok(())
    }
    fn interrupts(&self, b: &impl Barrier, enabled: bool) -> Result<()> {
        if let Some(global) = &self.global {
            let bit = 1 << self.cfg.port;
            update(global, GLB_INT_EN, bit, if enabled { bit } else { 0 })?;
        }
        self.local(b, enabled)
    }
    // linux: mon_clear, mon_irq_clear. Write a clear register that keeps its
    // value on some parts back to zero, after the clear has taken effect.
    fn pulse(&self, b: &impl Barrier, r: Reg<u32>, bits: u32) {
        self.m.write(r, bits);
        b.fence(Fence::Full);
        if self.at.sticky {
            self.m.write(r, 0);
            b.fence(Fence::Full);
        }
    }
    // linux: mon_irq_clear and mon_glb_irq_clear. These may cross a page.
    fn ack(&self, b: &impl Barrier) {
        self.pulse(b, self.at.ack, self.at.events());
        if let Some(global) = &self.global {
            global.write(GLB_INT_CLR, 1 << self.cfg.port);
            b.fence(Fence::Full);
        }
    }
    fn clear(&self, b: &impl Barrier, all: bool) {
        let bits = if all {
            MON_CLEAR_ALL_BIT
        } else {
            MON_CLEAR_BIT
        };
        self.pulse(b, self.at.clear, bits);
    }
    fn program(&self, p: Plan) {
        self.m.write(self.at.window, p.ticks);
        self.m.write(self.at.high, p.high);
        self.m.write(self.at.medium, p.medium);
        self.m.write(self.at.low, p.low);
        self.m.write(self.at.limits, p.counts);
        self.m.write(self.at.actions, ZONE_ACTIONS);
        self.m.write(self.at.mask, self.cfg.mask);
        self.m.write(self.at.matching, self.cfg.matching);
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
        let p = self.plan(zones)?;
        self.transition(h, State::Running, |this| {
            this.arm(h, p, true)?;
            this.plan = Some(p);
            Ok(())
        })
    }
    /// Restart sampling at different thresholds, discarding partial data.
    pub fn configure(&mut self, h: &(impl Diag + Barrier), zones: Zones) -> Result<()> {
        self.active()?;
        let p = self.plan(zones)?;
        self.transition(h, State::Running, |this| {
            this.arm(h, p, false)?;
            this.plan = Some(p);
            Ok(())
        })
    }
    /// Apply a new throttle setting without changing the window. Version 5 has
    /// no throttle field.
    pub fn throttle(&mut self, h: &(impl Diag + Barrier), adjustment: u8) -> Result<()> {
        self.active()?;
        if !self.at.throttle || u32::from(adjustment) > THROTTLE_MASK {
            return Err(Error::Invalid(Invalid::Config));
        }
        self.transition(h, State::Running, |this| {
            this.cfg.throttle = adjustment;
            this.enable(h, true)
        })
    }
    // linux: get_zone, get_zone_count, mon_get_zone_stats.
    fn measure(&self, latched: u8, p: Plan) -> Result<Sample> {
        let events = latched | pending(&self.m, self.at)?;
        // All four counters may saturate. The following peak read detects removal.
        let counts = self.m.read(self.at.counts);
        let zone = highest(events, counts);
        let raw = self.m.read(self.at.peaks.at(zone as usize, 4));
        // Byte-granularity peak counters can legitimately read all ones.
        if raw == u32::MAX {
            read(&self.m, self.at.window)?;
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
        if self.plan(g.zones(self.cfg)?)? != current {
            return Err(Invalid::Tuning.into());
        }
        self.transition(h, State::Running, |this| {
            this.enable(h, false)?;
            let sample = this.measure(irq.map_or(0, Irq::events), current)?;
            let (next, decision) = g.stage(sample.peak_bytes);
            let plan = this.plan(next.zones(this.cfg)?)?;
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
