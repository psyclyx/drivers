//! Selected error record access. Keep the selector and its dependent
//! register accesses on one CPU, including at CPU power transitions.
use crate::{
    Ack, Config, Invalid, Report, Result, Unsupported,
    error::bus,
    regs::{self as r, Status},
    wire::decode,
};
use arm_sysreg::{Access, ErrorSync, Register};
use hw::{Diag, lifecycle::enter};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No access.
    Attached,
    /// Saving control registers and enabling reporting.
    Starting,
    /// Ready for error interrupts.
    Running,
    /// Restoring reporting after power loss.
    Resuming,
    /// Returning control to firmware.
    Stopping,
    /// No further reads.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Resuming => Configured,
        Stopping => Configured,
        Stopped => Stopped,
    }
}
/// Records to inspect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Kryo local fault PPI.
    Local,
    /// Kryo shared cache SPI.
    Shared,
    /// Exynos interrupt or all owned records on resume.
    All,
}

#[derive(Clone)]
struct Bank<S>(S);
impl<S: Access> Bank<S> {
    #[inline]
    fn read(&self, reg: Register) -> Result<u64> {
        self.0.read(reg).map_err(bus)
    }
    #[inline]
    fn write(&self, reg: Register, v: u64) -> Result<()> {
        self.0.write(reg, v).map_err(bus)?;
        self.0.isb().map_err(bus)
    }
    #[inline]
    fn select(&self, index: u16) -> Result<()> {
        self.write(r::ERRSELR_EL1, u64::from(index))
    }
    fn preload(&self) -> Result<bool> {
        // ERR0MISC0 also contains the cache way, level and index
        // (Cortex-A55 TRM 3.3.5). Keep a live record intact.
        let status = Status(self.read(r::ERXSTATUS_EL1)?);
        if status.is_set(Status::VALID) {
            return Ok(false);
        }
        self.write(r::ERXMISC0_EL1, r::KRYO_OVERFLOW)?;
        Ok(true)
    }
    fn capture(&self, cfg: Config, index: u16) -> Result<Option<Report>> {
        self.select(index)?;
        let status = Status(self.read(r::ERXSTATUS_EL1)?);
        if !status.is_set(Status::VALID) {
            return Ok(None);
        }
        let exynos = matches!(cfg, Config::Exynos(_));
        let address = if exynos && status.is_set(Status::AV) {
            Some(self.read(r::ERXADDR_EL1)?)
        } else {
            None
        };
        let misc = if !exynos || status.is_set(Status::MV) {
            Some(self.read(r::ERXMISC0_EL1)?)
        } else {
            None
        };
        let misc1 = if exynos && status.is_set(Status::MV) {
            Some(self.read(r::ERXMISC1_EL1)?)
        } else {
            None
        };
        Ok(Some(Report {
            index,
            status,
            address,
            misc,
            misc1,
            decoded: decode(cfg, index, status, misc.unwrap_or(0)),
        }))
    }
    fn acknowledge(&self, record: Report) -> Result<()> {
        if let Some(status) = record.clear() {
            self.write(r::ERXSTATUS_EL1, status)?;
            if record.decoded.ack == Ack::External {
                self.write(r::ERXMISC0_EL1, 0)?;
                self.write(r::ERXMISC1_EL1, 0)?;
            }
        }
        Ok(())
    }
}

/// A CPU-local error monitor with optional ownership of the shared bank.
pub struct Controller<S> {
    bank: Bank<S>,
    cfg: Config,
    state: State,
    count: u16,
    saved: [Option<u64>; 2],
    pending: u8,
}
impl<S: ErrorSync> Controller<S> {
    /// Bind without accessing any EL1 registers.
    pub const fn new(port: S, cfg: Config) -> Self {
        Self {
            bank: Bank(port),
            cfg,
            state: State::Attached,
            count: 0,
            saved: [None; 2],
            pending: 0,
        }
    }
    /// Current phase.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Active configuration.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Maximum number of reports per complete scan.
    pub const fn capacity(&self) -> usize {
        self.count as usize
    }
    /// A counter reload was deferred to preserve a pending report.
    pub const fn pending(&self) -> bool {
        self.pending != 0
    }
    fn program(&mut self, index: u16) -> Result<()> {
        self.bank.write(r::ERXCTLR_EL1, r::KRYO_CONTROL)?;
        self.pending |= 1 << index;
        if self.bank.preload()? {
            self.pending &= !(1 << index);
        }
        Ok(())
    }
    /// Retry deferred counter loads after draining valid records.
    /// Leave retained bus responses untouched. True means all reloads
    /// have completed. Serialize with selector access in the IRQ path.
    pub fn rearm(&mut self) -> Result<bool> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        for i in 0..2 {
            if self.pending & (1 << i) != 0 {
                self.bank.select(i)?;
                if self.bank.preload()? {
                    self.pending &= !(1 << i);
                }
            }
        }
        Ok(!self.pending())
    }
    /// Discover available banks and preserve original Kryo controls.
    /// Retry a partially completed start or call [Self::stop] to unwind.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Starting | State::Stopped
        ) {
            return Err(Invalid::State.into());
        }
        let n = self.bank.read(r::ERRIDR_EL1)? as u16;
        let need = match self.cfg {
            Config::Kryo { shared, .. } => 1 + u16::from(shared),
            Config::Exynos(_) => n,
        };
        if n == 0 || n < need {
            return Err(Unsupported::Records(n).into());
        }
        self.count = need;
        enter(h, &mut self.state, State::Starting);
        if matches!(self.cfg, Config::Kryo { .. }) {
            for i in 0..need {
                self.bank.select(i)?;
                let saved = &mut self.saved[usize::from(i)];
                if saved.is_none() {
                    *saved = Some(self.bank.read(r::ERXCTLR_EL1)?);
                }
                self.program(i)?;
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Restore the owned counters after power loss. Service [Source::All]
    /// before unmasking interrupts. Linux kryo_pmu_cpu_pm_notify.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Running | State::Resuming) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Resuming);
        let n = self.bank.read(r::ERRIDR_EL1)? as u16;
        if n < self.count || (matches!(self.cfg, Config::Exynos(_)) && n != self.count) {
            return Err(Unsupported::Records(n).into());
        }
        if matches!(self.cfg, Config::Kryo { .. }) {
            for i in 0..self.count {
                self.bank.select(i)?;
                self.program(i)?;
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Bind an IRQ context to this CPU. Quiesce all copies before
    /// changing bank ownership.
    pub fn irq_handle(&self) -> Result<IrqHandle<S>>
    where
        S: Clone,
    {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        Ok(IrqHandle {
            bank: self.bank.clone(),
            cfg: self.cfg,
            count: self.count,
        })
    }
    /// Return original control fields. Error payloads and counters are
    /// live state and are never replaced with values from handoff.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        for (i, v) in self.saved.iter_mut().enumerate().rev() {
            if let Some(original) = *v {
                self.bank.select(i as u16)?;
                self.bank.write(r::ERXCTLR_EL1, original)?;
                *v = None;
            }
        }
        self.count = 0;
        self.pending = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Return the CPU access port.
    pub fn into_inner(self) -> S {
        self.bank.0
    }
}

/// Snapshot and acknowledge RAS records on the owning CPU.
#[derive(Clone)]
pub struct IrqHandle<S> {
    bank: Bank<S>,
    cfg: Config,
    count: u16,
}
impl<S: ErrorSync> IrqHandle<S> {
    /// Capture valid records into consecutive output slots and return
    /// their count. The destination is cleared on entry. If access
    /// fails, earlier results remain available, including the last
    /// record if the failure happened during acknowledgement.
    #[inline]
    pub fn take_irq(&self, source: Source, out: &mut [Option<Report>]) -> Result<usize> {
        out.fill(None);
        let (base, count) = match (self.cfg, source) {
            (Config::Kryo { .. }, Source::Local) => (0, 1),
            (Config::Kryo { shared: true, .. }, Source::Shared) => (1, 1),
            (_, Source::All) => (0, self.count),
            _ => return Err(Invalid::Source.into()),
        };
        if out.len() < usize::from(count) {
            return Err(Invalid::Capacity.into());
        }
        let reverse = matches!(self.cfg, Config::Kryo { .. });
        if !reverse {
            self.bank.0.esb().map_err(bus)?;
        }
        let mut used = 0;
        for n in 0..count {
            let index = base + if reverse { count - 1 - n } else { n };
            if let Some(report) = self.bank.capture(self.cfg, index)? {
                out[used] = Some(report);
                used += 1;
                self.bank.acknowledge(report)?;
            }
        }
        Ok(used)
    }
}
