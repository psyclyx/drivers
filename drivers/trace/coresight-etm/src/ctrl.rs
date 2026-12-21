//! Processor-local execution.
use crate::{
    Caps, Config, Fault, Interface, Invalid, Plan, Result, Snapshot, Wait,
    error::bus,
    port::Window,
    program,
    regs::{
        IDLE, PMSTABLE, PU, TRCCONFIGR, TRCPDCR, TRCPRGCTLR, TRCSSCSR, TRCSTATR, TRCTRACEIDR,
        TRCVICTLR, TRCVIIECTLR, TRCVISSCTLR,
    },
};
use arm_sysreg::{
    Access, TraceSync,
    trace::{self, ENABLES, TRFCR_EL1},
};
use hw::{Barrier, Fence, Hal, lifecycle::enter, wait};
use hw::{Bound, time::us};
/// Bounded processor trace transitions.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Timeouts {
    /// Idle and active state changes.
    pub transition: Bound,
    /// Power management stable.
    pub stable: Bound,
}
impl Timeouts {
    /// linux: TIMEOUT_US, coresight_timeout_action.
    pub const LINUX: Self = Self {
        transition: Bound::new(us(100), us(1)),
        stable: Bound::new(us(100), us(1)),
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Host configured the interface.
    Attached,
    /// Claiming and programming the source.
    Starting,
    /// Tracing enabled.
    Running,
    /// Draining trace and restoring host state.
    Stopping,
    /// Dynamic event state retained.
    Suspended,
    /// Retry stop before removing the trace path.
    Failed,
    /// Resources released.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Stopping => Handoff,
        Suspended => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Single owner of one CPU's trace source.
pub struct Controller<'a, I: Interface> {
    bank: I,
    cfg: Config<'a>,
    state: State,
    caps: Option<Caps>,
    saved: Option<Snapshot>,
    power: Option<u32>,
    filter: Option<u64>,
    armed: bool,
}

impl<'a, I: Interface> Controller<'a, I> {
    /// Record the CPU-bound transport and configuration without access.
    pub const fn new(bank: I, cfg: Config<'a>) -> Self {
        Self {
            bank,
            cfg,
            state: State::Attached,
            caps: None,
            saved: None,
            power: None,
            filter: None,
            armed: false,
        }
    }
    /// Lifecycle phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Context captured across a power transition.
    pub const fn snapshot(&self) -> Option<Snapshot> {
        self.saved
    }
    /// Check architecture, authorization and resource counts.
    pub fn identify(&self) -> Result<Caps> {
        self.bank.identify()
    }
    /// Replace the configuration before the next session.
    pub fn configure(&mut self, cfg: Config<'a>) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.cfg = cfg;
        Ok(())
    }
    /// Acquire the source, apply its configuration and wait for active.
    pub async fn start(&mut self, h: &(impl Hal + ?Sized)) -> Result<Caps> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.activate(h).await
    }
    /// Recheck identity and restore the retained context on the same PE.
    pub async fn resume(&mut self, h: &(impl Hal + ?Sized)) -> Result<Caps> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.activate(h).await
    }
    async fn activate(&mut self, h: &(impl Hal + ?Sized)) -> Result<Caps> {
        enter(h, &mut self.state, State::Starting);
        let r = self.prepare(h).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    async fn prepare(&mut self, h: &(impl Hal + ?Sized)) -> Result<Caps> {
        let caps = self.identify()?;
        if self.caps.is_some_and(|old| old != caps) {
            return Err(Fault::Changed.into());
        }
        let plan = self.cfg.plan(caps, I::SYSTEM)?;
        let mut ss = [0; 8];
        for (i, v) in ss
            .iter_mut()
            .enumerate()
            .take(usize::from(caps.resources.single))
        {
            *v = self.bank.read(TRCSSCSR.at(i, 4))?;
            if self.cfg.events.single.get(i).is_some_and(|s| s.pe != 0)
                && (*v & 8 == 0 || caps.resources.processors == 0)
            {
                return Err(crate::Unsupported::Feature.into());
            }
        }
        self.bank.claim(h)?;
        if self.bank.control(TRCPRGCTLR)? & 1 != 0 {
            return Err(Fault::Busy.into());
        }
        let filter = if caps.filtering {
            let value = self.bank.cpu().read(TRFCR_EL1).map_err(bus)?;
            if value & ENABLES != 0 {
                return Err(Fault::Busy.into());
            }
            Some(value)
        } else {
            None
        };
        self.caps = Some(caps);
        self.write(h, TRCPRGCTLR, 0)?;
        self.wait(h, Wait::Idle, IDLE, true, self.cfg.timeouts.transition)
            .await?;
        {
            let w = self.bank.window(h)?;
            program::program(&w, caps, &self.cfg, plan, self.saved.as_ref(), ss)?;
        }
        self.bank.cpu().isb().map_err(bus)?;
        self.readback(caps, plan)?;
        if self.cfg.request_power {
            let old = self.bank.control(TRCPDCR)?;
            self.power = Some(old);
            self.write(h, TRCPDCR, old | PU)?;
            if self.bank.control(TRCPDCR)? & PU == 0 {
                return Err(Fault::Write(TRCPDCR.offset).into());
            }
        }
        if let Some(old) = filter
            && let Some(val) = plan.trfcr(old)
        {
            self.filter = Some(old);
            self.set_filter(val)?;
        }
        // No write to the enable bit can happen before filter setup.
        h.fence(Fence::Full);
        self.bank.cpu().isb().map_err(bus)?;
        self.armed = true;
        self.write(h, TRCPRGCTLR, 1)?;
        self.wait(h, Wait::Active, IDLE, false, self.cfg.timeouts.transition)
            .await?;
        self.bank.verify()?;
        self.saved = None;
        Ok(caps)
    }
    fn readback(&self, caps: Caps, plan: Plan) -> Result<()> {
        if let Some(id) = self.cfg.id
            && self.bank.control(TRCTRACEIDR)? & 127 != u32::from(id.get())
        {
            return Err(Fault::Write(TRCTRACEIDR.offset).into());
        }
        let mask = (u32::from(caps.secure) | (u32::from(caps.nonsecure & 7) << 4)) << 16;
        for (reg, value, bits) in [
            (
                TRCVICTLR,
                plan.view_with(self.saved.as_ref()),
                mask | 0xcff | if plan.points != 0 { 1 << 9 } else { 0 },
            ),
            (TRCVIIECTLR, plan.ranges, u32::MAX),
            (TRCVISSCTLR, plan.points, u32::MAX),
            (TRCCONFIGR, plan.config, 0x7fd8),
        ] {
            if (self.bank.control(reg)? ^ value) & bits != 0 {
                return Err(Fault::Write(reg.offset).into());
            }
        }
        program::check_filters(&self.bank, &self.cfg, plan, caps)
    }
    fn set_filter(&self, value: u64) -> Result<()> {
        let cpu = self.bank.cpu();
        trace::write(cpu, value).map_err(bus)?;
        if (cpu.read(TRFCR_EL1).map_err(bus)? ^ value) & (ENABLES | trace::TS_MASK) != 0 {
            return Err(Fault::Filter.into());
        }
        Ok(())
    }
    fn write(&mut self, h: &(impl Barrier + ?Sized), reg: hw::Reg<u32>, v: u32) -> Result<()> {
        {
            let w = self.bank.window(h)?;
            w.write(reg, v)?;
            w.verify()?;
        }
        self.bank.cpu().isb().map_err(bus)
    }
    async fn wait(
        &self,
        h: &(impl Hal + ?Sized),
        what: Wait,
        mask: u32,
        set: bool,
        bound: Bound,
    ) -> Result<()> {
        // linux: etm4x_wait_status. System registers need ISB on every poll.
        wait::until(h, what, bound, || {
            if I::SYSTEM
                && let Err(e) = self.bank.cpu().isb()
            {
                return Some(Err(bus(e)));
            }
            match self.bank.control(TRCSTATR) {
                Ok(status) if (status & mask != 0) == set => Some(Ok(())),
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Drain and retain sequencer state, start-stop status, single shots
    /// and counter values for a CPU context loss.
    pub async fn suspend(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.close(h, true).await
    }
    /// Drain before relinquishing the path. Can retry interrupted starts,
    /// suspends or stops. A suspended unit requires no hardware access.
    pub async fn stop(&mut self, h: &(impl Hal + ?Sized)) -> Result<()> {
        self.close(h, false).await
    }
    async fn close(&mut self, h: &(impl Hal + ?Sized), suspend: bool) -> Result<()> {
        enter(h, &mut self.state, State::Stopping);
        let result = self.quiesce(h, suspend).await;
        let next = if result.is_err() {
            State::Failed
        } else if suspend {
            State::Suspended
        } else {
            self.caps = None;
            self.saved = None;
            State::Stopped
        };
        enter(h, &mut self.state, next);
        result
    }
    async fn quiesce(&mut self, h: &(impl Hal + ?Sized), suspend: bool) -> Result<()> {
        if self.armed || self.power.is_some() || self.filter.is_some() {
            self.bank.verify()?;
        }
        if let Some(word) = self.filter {
            self.set_filter(trace::paused(word))?;
            self.filter = None;
        }
        if self.armed {
            // linux: etm4_disable_trace_unit. Complete generated trace
            // before disabling the unit or returning the buffer downstream.
            h.fence(Fence::Full);
            self.bank.cpu().isb().map_err(bus)?;
            self.bank.cpu().tsb_csync().map_err(bus)?;
            self.write(h, TRCPRGCTLR, 0)?;
            self.wait(h, Wait::Stable, PMSTABLE, true, self.cfg.timeouts.stable)
                .await?;
            if self.bank.control(TRCPRGCTLR)? & 1 != 0 {
                return Err(Fault::Write(TRCPRGCTLR.offset).into());
            }
            if suspend {
                self.saved = Some(Snapshot::read(
                    &self.bank,
                    self.caps.ok_or(Invalid::State)?,
                )?);
            }
            self.armed = false;
        }
        if let Some(old) = self.power {
            self.write(h, TRCPDCR, old)?;
            if (self.bank.control(TRCPDCR)? ^ old) & PU != 0 {
                return Err(Fault::Write(TRCPDCR.offset).into());
            }
            self.power = None;
        }
        self.bank.release(h)
    }
}
