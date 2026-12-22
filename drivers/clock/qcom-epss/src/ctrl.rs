//! CPU performance domains, cycle counters, thermal pressure and limit IRQs.
use crate::{
    Error, Fault, Inputs, Invalid, Point, Result, Table, Unsupported,
    regs::read,
    regs::{
        GT_IRQ_STATUS, LUT_L_VAL, PERF_LOCK, REG_CYCLE_CNTR, REG_DOMAIN_STATE, REG_ENABLE,
        REG_INTR_CLR, REG_INTR_STATUS, REG_PERF_STATE,
    },
    table::floor,
};
use clock::{Demand, Provider};
use hw::{Diag, Mmio, Sleep, lifecycle::enter};
/// One frequency domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Input clocks.
    pub inputs: Inputs,
    /// Maximum number of cores.
    pub cores: u8,
    /// Number of four-byte table rows.
    pub rows: u8,
    /// Require the firmware enable bit.
    pub check_enable: bool,
    /// Per-core accumulators available.
    pub per_core: bool,
}

impl Config {
    /// Holi EPSS geometry. The enable register is unreliable.
    pub const fn holi(inputs: Inputs, cores: u8) -> Self {
        Self {
            inputs,
            cores,
            rows: 12,
            check_enable: false,
            per_core: true,
        }
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware accesses.
    Attached,
    /// Reading firmware state.
    Starting,
    /// Ready for frequency changes.
    Running,
    /// Boot requests restored.
    Stopped,
    /// Discovery failed.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Sources sampled by the interrupt handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Requested rate exceeds a hardware limit.
    pub limited: bool,
}

/// Level interrupt view. The interrupt controller masks the line on entry.
#[derive(Clone)]
pub struct IrqHandle<M> {
    m: M,
}
impl<M: Mmio> IrqHandle<M> {
    /// linux: dcvsh_handle_isr. GT is acknowledged after mitigation ends.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        Ok(Irq {
            limited: read(&self.m, REG_INTR_STATUS)? & GT_IRQ_STATUS != 0,
        })
    }
}
/// Hardware limit state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// No mitigation in progress.
    Clear,
    /// Actual rate in hertz, schedule the next poll.
    Capped(u64),
    /// Target reached, unmask the IRQ.
    Restored,
}

impl Limit {
    /// linux: LIMITS_POLLING_DELAY_MS.
    pub const POLL: core::time::Duration = hw::time::ms(10);
}
/// Extend a wrapping 32-bit tick count. Assumes at most one wrap between samples.
#[inline]
pub const fn extend_cycles(total: u64, sample: u32) -> u64 {
    total.wrapping_add(sample.wrapping_sub(total as u32) as u64)
}
/// One domain with optional performance lock and SDPM mirrors.
pub struct Controller<M, const N: usize = 0> {
    m: M,
    pdmem: Option<M>,
    sdpm: [M; N],
    cfg: Config,
    state: State,
    table: Table,
    boot: u8,
    cycles: [u64; 7],
    limited: bool,
}
impl<M: Mmio> Controller<M> {
    /// Attach a cluster without mirrors.
    pub const fn new(m: M, cfg: Config) -> Self {
        Self::with_support(m, None, [], cfg)
    }
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    /// Attach with an optional PDMEM performance index and SDPM MHz mirrors.
    pub const fn with_support(m: M, pdmem: Option<M>, sdpm: [M; N], cfg: Config) -> Self {
        Self {
            m,
            pdmem,
            sdpm,
            cfg,
            state: State::Attached,
            table: Table::empty(),
            boot: 0,
            cycles: [0; 7],
            limited: false,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Borrow the published table.
    pub fn table(&self) -> Result<&Table> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(&self.table)
    }
    fn index(&self) -> Result<u8> {
        let raw = read(&self.m, REG_PERF_STATE)?;
        if raw >= u32::from(self.cfg.rows) {
            return Err(Error::Device(Fault::Index(raw)));
        }
        Ok(raw as u8)
    }
    fn actual_row(&self, index: u8) -> Result<Point> {
        // Firmware may park on a repeated terminal row. Retain the raw
        // selector so shutdown can restore it exactly.
        let rows = self.table()?.points();
        Ok(Point {
            index,
            ..rows[(index as usize).min(rows.len() - 1)]
        })
    }
    fn discover(&mut self) -> Result<u8> {
        let c = self.cfg;
        if c.cores == 0 {
            return Err(Error::Invalid(Invalid::Config));
        }
        if c.check_enable && read(&self.m, REG_ENABLE)? & 1 == 0 {
            return Err(Error::Unsupported(Unsupported::Disabled));
        }
        self.table.load(&self.m, c.inputs, c.rows, c.cores)?;
        self.index()
    }
    /// Discover performance states and adopt the firmware request.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state == State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        match self.discover() {
            Ok(boot) => {
                self.boot = boot;
                self.cycles = [0; 7];
                self.limited = false;
                enter(h, &mut self.state, State::Running);
                Ok(())
            }
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e)
            }
        }
    }
    /// Current requested operating point, independent of hardware throttling.
    #[inline]
    pub fn requested(&self) -> Result<Point> {
        self.table()?;
        self.actual_row(self.index()?)
    }
    /// Rate reported by hardware in XO quanta.
    #[inline]
    pub fn observed(&self) -> Result<u64> {
        self.table()?;
        Ok(u64::from(read(&self.m, REG_DOMAIN_STATE)? & LUT_L_VAL) * u64::from(self.cfg.inputs.xo))
    }
    fn mirrors(&self, p: Point) {
        for m in &self.sdpm {
            m.write(PERF_LOCK, (p.hz / 1_000_000) as u32);
        }
    }
    // linux: qcom_cpufreq_hw_target_index.
    #[inline]
    fn apply(&mut self, p: Point) -> Result<()> {
        let old = self.requested()?;
        let index = u32::from(p.index);
        if let Some(m) = &self.pdmem {
            m.write(PERF_LOCK, index);
        }
        if old.hz < p.hz {
            self.mirrors(p);
        }
        self.m.write(REG_PERF_STATE, index);
        let got = read(&self.m, REG_PERF_STATE)?;
        if got != index {
            return Err(Error::Device(Fault::Readback(got)));
        }
        if old.hz >= p.hz {
            self.mirrors(p);
        }
        Ok(())
    }
    /// Fast switch by validated table index. The caller admits boost.
    #[inline]
    pub fn set_index(&mut self, index: u8, boost: bool) -> Result<Point> {
        let p = *self
            .table()?
            .points()
            .get(index as usize)
            .ok_or(Error::Invalid(Invalid::Index(index)))?;
        if p.boost && !boost {
            return Err(Error::Invalid(Invalid::Boost));
        }
        self.apply(p)?;
        Ok(p)
    }
    /// Raise the request to at least `hz` or report an unavailable rate.
    #[inline]
    pub fn set(&mut self, hz: u64, boost: bool) -> Result<Point> {
        let p = self.table()?.select(hz, boost)?;
        self.apply(p)?;
        Ok(p)
    }
    /// Extended cycle count for the local core ordinal. On the alternate
    /// source it advances at the undivided rate, twice per core cycle.
    #[inline]
    pub fn cycles(&mut self, core: u8) -> Result<u64> {
        self.table()?;
        if core >= self.cfg.cores {
            return Err(Error::Invalid(Invalid::Core(core)));
        }
        let i = if self.cfg.per_core {
            core as usize + 1
        } else {
            0
        };
        let raw = self.m.read(REG_CYCLE_CNTR.at(i, 4));
        if raw == u32::MAX {
            read(&self.m, REG_PERF_STATE)?;
        }
        let total = &mut self.cycles[if i == 0 { 0 } else { core as usize }];
        *total = extend_cycles(*total, raw);
        Ok(*total)
    }
    /// Independent limit interrupt view.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle { m: self.m.clone() }
    }
    /// Begin mitigation. Unrelated sources are left pending.
    pub fn on_irq(&mut self, irq: Irq) -> Result<Limit> {
        self.table()?;
        self.limited |= irq.limited;
        self.poll_limit()
    }
    /// linux: limits_dcvsh_poll. Keep the line masked while capped and
    /// retry [Fault::LimitPending] after [Limit::POLL].
    pub fn poll_limit(&mut self) -> Result<Limit> {
        self.table()?;
        if !self.limited {
            return Ok(Limit::Clear);
        }
        let actual = self.observed()?;
        let target = self.requested()?.hz;
        // The alternate clock need not be an integer multiple of XO.
        if actual + u64::from(self.cfg.inputs.xo) / 2 < target {
            return Ok(Limit::Capped(actual));
        }
        self.ack()?;
        Ok(Limit::Restored)
    }
    fn ack(&mut self) -> Result<()> {
        self.m.write(REG_INTR_CLR, GT_IRQ_STATUS);
        // GT can reassert while the observed frequency is being sampled.
        // Drain the write and retain masked ownership until it stays clear.
        if read(&self.m, REG_INTR_STATUS)? & GT_IRQ_STATUS != 0 {
            return Err(Error::Device(Fault::LimitPending));
        }
        self.limited = false;
        Ok(())
    }
    /// With interrupts quiesced, restore the boot frequency. A pending
    /// GT interrupt keeps the controller running for retry.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.apply(self.actual_row(self.boot)?)?;
        if self.limited {
            self.ack()?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<M: Mmio, const N: usize> Provider for Controller<M, N> {
    type Id = ();
    type Error = Error;
    fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        (): (),
        demand: Demand,
    ) -> impl core::future::Future<Output = Result<()>> {
        core::future::ready(floor(demand).and_then(|hz| self.set(hz, false)).map(|_| ()))
    }
}
