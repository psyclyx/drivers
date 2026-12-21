//! Group programming and FIFO ownership. Linux zuma-itmon.c,
//! itmon_en_*, itmon_init_by_group, itmon_pop_errlog and itmon_pd_sync.
use crate::{
    Direction, Error, Fault, Frozen, Group, Invalid, Node, Path, Record, Result, Unsupported,
    regs::{
        DBG_CTL, ERR_LOG_CLR, ERR_LOG_EN, ERR_LOG_EN_NODE, ERR_LOG_INFO_0, ERR_LOG_POP,
        ERR_LOG_STAT, FIXED_DET_EN, INT_EN, INTEND_ACCESS_INT_EN, PROT_CHK_EN, PRTCHK_END_ADDR_LOW,
        PRTCHK_M_CTL, PRTCHK_S_CTL, PRTCHK_START_ADDR_LOW, PRTCHK_START_END_ADDR_UPPER, TMOUT_CTL,
        TMOUT_EN, TMOUT_FRZ_STAT, TMOUT_ID, TMOUT_POINT_ADDR, TMOUT_WR_ID,
    },
    zuma::MAX_NODES,
};
use hw::{Diag, Mmio, Reg, lifecycle::enter};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Register window bound.
    Attached,
    /// Detectors programmed, interrupt disabled.
    Configured,
    /// Monitoring enabled.
    Running,
    /// Power can be removed.
    Suspended,
    /// Group disabled.
    Stopped,
    /// Hardware settings uncertain.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Configured => Configured,
        Running => Running,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Inclusive 48-bit address match shared by all protocol checkers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detection {
    /// First address.
    pub start: u64,
    /// Last address.
    pub end: u64,
}

impl Detection {
    /// Start low, end low, and the packed upper halfwords.
    pub const fn words(self) -> Result<[u32; 3]> {
        if self.start > self.end || self.end >= 1 << 48 {
            return Err(Error::Invalid(Invalid::Window));
        }
        Ok([
            self.start as u32,
            self.end as u32,
            (self.start >> 32) as u32 | ((self.end >> 32) as u32) << 16,
        ])
    }
}
/// Target timeout configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeout {
    /// Counter value in hardware units.
    pub ticks: u32,
    /// Latch outstanding transactions.
    pub freeze: bool,
}

impl Timeout {
    /// Linux TMOUT_VAL.
    pub const LINUX: Self = Self {
        ticks: 0xf_ffff,
        freeze: false,
    };
    /// Control register including the enable bit.
    pub const fn word(self) -> Result<u32> {
        if self.ticks == 0 || self.ticks >= 1 << 28 {
            return Err(Error::Invalid(Invalid::Timeout));
        }
        Ok((self.ticks << 4) | ((self.freeze as u32) << 1) | 1)
    }
}
/// Local detector settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// Include the detector in the error FIFO.
    pub report: bool,
    /// Read/write response and burst-length checks (low four bits).
    pub protocol: u8,
    /// Include this node in the address comparison.
    pub address: bool,
    /// Optional response timeout.
    pub timeout: Option<Timeout>,
}

impl Settings {
    /// Disable all checks and error reporting.
    pub const OFF: Self = Self {
        report: false,
        protocol: 0,
        address: false,
        timeout: None,
    };
    /// Linux node defaults. Hardware supports extra optional timers
    /// on the memory data network.
    #[must_use]
    pub const fn linux(node: &Node) -> Self {
        let timer = matches!(node.group.path(), Path::Config) && node.timeout.is_some();
        Self {
            report: true,
            protocol: 15,
            address: false,
            timeout: if timer { Some(Timeout::LINUX) } else { None },
        }
    }
    fn words(self, cfg: Config, node: &Node) -> Result<(u32, u32)> {
        if self.address && cfg.detection.is_none() {
            return Err(Invalid::Window.into());
        }
        if self.protocol > 15 {
            return Err(Invalid::Protocol.into());
        }
        let mut checks = u32::from(self.protocol);
        if self.address {
            checks |= INTEND_ACCESS_INT_EN;
        }
        let timeout = if let Some(t) = self.timeout {
            if node.timeout.is_none() {
                return Err(Unsupported::Timeout.into());
            }
            if t.freeze && !cfg.freeze {
                return Err(Unsupported::Freeze.into());
            }
            t.word()?
        } else {
            0
        };
        Ok((checks, timeout))
    }
}
/// Physical group capabilities and common detector settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Hardware bank corresponding to this mapping.
    pub group: Group,
    /// Generate an IRQ for errors.
    pub interrupts: bool,
    /// Timeout capture RAM present.
    pub freeze: bool,
    /// Bounds for nodes using intended access detection.
    pub detection: Option<Detection>,
}

impl Config {
    /// Linux global switches for the Zuma group table. Only opt into
    /// freeze when the caller knows the bank implements capture RAM.
    #[must_use]
    pub const fn linux(group: Group) -> Self {
        Self {
            group,
            interrupts: true,
            freeze: false,
            detection: None,
        }
    }
    /// The Linux enable function uses bit five for fixed detection.
    #[must_use]
    pub const fn control(self) -> u32 {
        ERR_LOG_EN
            | TMOUT_EN
            | PROT_CHK_EN
            | FIXED_DET_EN
            | if self.interrupts { INT_EN } else { 0 }
    }
}

#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

fn control(m: &impl Mmio, value: u32) -> Result<()> {
    m.write(DBG_CTL, value);
    if read(m, DBG_CTL)? & 0x2f != value {
        return Err(Fault::Control.into());
    }
    Ok(())
}
fn node_control(m: &impl Mmio, n: &Node, check: u32, timeout: u32) -> Result<()> {
    let base = if n.initiator() {
        PRTCHK_M_CTL
    } else {
        PRTCHK_S_CTL
    };
    let reg = base.at(n.check.into(), 4);
    m.write(reg, check);
    if read(m, reg)? & 31 != check {
        return Err(Fault::Node(n.id).into());
    }
    if let Some(slot) = n.timeout {
        let reg = TMOUT_CTL.at(slot.into(), 4);
        m.write(reg, timeout);
        if read(m, reg)? & !0xc != timeout {
            return Err(Fault::Node(n.id).into());
        }
    }
    Ok(())
}
fn reports(m: &impl Mmio, mask: u32, value: u32) -> Result<()> {
    let prior = read(m, ERR_LOG_EN_NODE)?;
    m.write(ERR_LOG_EN_NODE, (prior & !mask) | (value & mask));
    if read(m, ERR_LOG_EN_NODE)? & mask != value & mask {
        return Err(Fault::Control.into());
    }
    Ok(())
}
fn words(m: &impl Mmio, base: Reg<u32>) -> [u32; 7] {
    // Payload words may be all ones. Always follow with a status read.
    core::array::from_fn(|i| m.read(base.at(i, 4)))
}
/// One bounded FIFO service operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Entry consumed, if any.
    pub record: Option<Record>,
    /// Remaining hardware status after service.
    pub pending: u32,
    /// Timeout capture banks awaiting inspection.
    pub frozen: u32,
}

/// Shared interrupt view. Serialize consumers per bank.
#[derive(Clone, Copy)]
pub struct IrqHandle<M> {
    m: M,
    cfg: Config,
}
impl<M: Mmio> IrqHandle<M> {
    /// Copy one entry, then advance. Acknowledge the final entry only
    /// after draining the FIFO. Recheck for concurrent arrivals.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take_irq(&self.m, self.cfg)
    }
}
#[inline]
fn take_irq(m: &impl Mmio, cfg: Config) -> Result<Irq> {
    let mut pending = read(m, ERR_LOG_STAT)?;
    let record = if pending == 0 {
        None
    } else {
        let raw = words(m, ERR_LOG_INFO_0);
        let enabled = read(m, ERR_LOG_EN_NODE)?;
        m.write(ERR_LOG_POP, 1);
        pending = read(m, ERR_LOG_STAT)?;
        if pending == 0 {
            m.write(ERR_LOG_CLR, 1);
            pending = read(m, ERR_LOG_STAT)?;
        }
        Some(Record {
            group: cfg.group,
            raw,
            enabled,
        })
    };
    let frozen = if cfg.freeze {
        read(m, TMOUT_FRZ_STAT)? & cfg.group.mask()
    } else {
        0
    };
    Ok(Irq {
        record,
        pending,
        frozen,
    })
}
/// Selector addressing one transaction in a frozen bank.
pub(crate) const fn selector(
    banks: usize,
    bank: u8,
    direction: Direction,
    index: u8,
) -> Option<u32> {
    if (bank as usize) < banks && bank < 32 && index < direction.depth() {
        Some((bank as u32) << 16 | index as u32)
    } else {
        None
    }
}

/// ITMON register bank and its last confirmed detector settings.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    state: State,
    settings: [Settings; MAX_NODES],
}
impl<M: Mmio> Controller<M> {
    /// Attach without touching the register window.
    pub fn new(m: M, cfg: Config) -> Self {
        let mut settings = [Settings::OFF; MAX_NODES];
        for n in cfg.group.nodes() {
            settings[usize::from(n.id)] = Settings::linux(n);
        }
        Self {
            m,
            cfg,
            state: State::Attached,
            settings,
        }
    }
    /// Last lifecycle boundary.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Physical bank settings.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Last confirmed local configuration, including deferred settings
    /// made while the power domain was off.
    pub fn settings(&self, id: u8) -> Option<Settings> {
        self.cfg
            .group
            .node(id)
            .map(|_| self.settings[usize::from(id)])
    }
    /// Change one node. While stopped, defer programming until start.
    /// Keep old settings for a full replay after a hardware fault.
    pub fn set(&mut self, h: &(impl Diag + ?Sized), id: u8, settings: Settings) -> Result<()> {
        if self.state == State::Failed {
            return Err(Invalid::State.into());
        }
        let n = self.cfg.group.node(id).ok_or(Invalid::Node(id))?;
        let (checks, timer) = settings.words(self.cfg, n)?;
        if matches!(self.state, State::Running | State::Configured) {
            let m = &self.m;
            let mask = n.mask();
            let r = reports(m, mask, 0)
                .and_then(|()| node_control(m, n, checks, timer))
                .and_then(|()| {
                    if settings.report {
                        reports(m, mask, mask)
                    } else {
                        Ok(())
                    }
                });
            if let Err(e) = r {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        self.settings[usize::from(id)] = settings;
        Ok(())
    }
    /// Acquire the IRQ view. Do not use it while unpowered.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            m: self.m.clone(),
            cfg: self.cfg,
        }
    }
    /// Poll a single entry with interrupts masked.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        take_irq(&self.m, self.cfg)
    }
    /// Inspect captured requests without iterating over an unbounded
    /// stream. Skip a bank that has thawed since the interrupt.
    #[inline]
    pub fn frozen(&mut self, bank: u8, direction: Direction, index: u8) -> Result<Option<Frozen>> {
        if !self.cfg.freeze {
            return Err(Unsupported::Freeze.into());
        }
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let group = self.cfg.group;
        let point = selector(group.nodes().len(), bank, direction, index).ok_or(Invalid::Slot)?;
        let (reg, base) = match direction {
            Direction::Read => (TMOUT_POINT_ADDR, TMOUT_ID),
            Direction::Write => (TMOUT_POINT_ADDR.at(1, 0x20), TMOUT_WR_ID),
        };
        if read(&self.m, TMOUT_FRZ_STAT)? & (1 << bank) == 0 {
            return Ok(None);
        }
        self.m.write(reg, point);
        let raw = words(&self.m, base);
        let still_frozen = read(&self.m, TMOUT_FRZ_STAT)? & (1 << bank) != 0;
        Ok((still_frozen && raw[1] & 1 != 0).then_some(Frozen {
            group,
            bank,
            direction,
            index,
            raw,
        }))
    }

    /// Program all checks with the global interrupt disabled. Pass
    /// `clear` to discard stale entries at initial handoff only.
    pub fn configure(&mut self, h: &(impl Diag + ?Sized), clear: bool) -> Result<()> {
        if self.state == State::Running {
            return Err(Invalid::State.into());
        }
        let bounds = self.cfg.detection.map(Detection::words).transpose()?;
        let result = self.program(bounds, clear);
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Configured
            } else {
                State::Failed
            },
        );
        result
    }
    fn program(&self, bounds: Option<[u32; 3]>, clear: bool) -> Result<()> {
        let m = &self.m;
        read(m, DBG_CTL)?;
        control(m, 0)?;
        if clear {
            m.write(ERR_LOG_CLR, 1);
        }
        if let Some([lo, hi, upper]) = bounds {
            m.write(PRTCHK_START_ADDR_LOW, lo);
            m.write(PRTCHK_END_ADDR_LOW, hi);
            m.write(PRTCHK_START_END_ADDR_UPPER, upper);
        }
        let mut enabled = 0;
        for n in self.cfg.group.nodes() {
            let cfg = self.settings[usize::from(n.id)];
            let (checks, timeout) = cfg.words(self.cfg, n)?;
            node_control(m, n, checks, timeout)?;
            if cfg.report {
                enabled |= n.mask();
            }
        }
        reports(m, self.cfg.group.mask(), enabled)
    }
    fn gate(&mut self, h: &(impl Diag + ?Sized), next: State) -> Result<()> {
        let bits = if next == State::Running {
            self.cfg.control()
        } else {
            0
        };
        let result = control(&self.m, bits);
        enter(
            h,
            &mut self.state,
            if result.is_ok() { next } else { State::Failed },
        );
        result
    }
    /// Replay settings as needed and start monitoring. Preserve any
    /// inherited FIFO entries for the interrupt consumer.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Configured {
            self.configure(h, false)?;
        }
        self.gate(h, State::Running)
    }
    /// Stop global logging and interrupt generation before power loss.
    pub fn suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.gate(h, State::Suspended)
    }
    /// After power is restored, replay all programmed node controls.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        self.start(h)
    }
    /// Stop the powered bank and disable all node checks. Retain the
    /// software configuration and any pending records.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if matches!(self.state, State::Attached | State::Suspended) {
            return Err(Invalid::State.into());
        }
        self.gate(h, State::Stopped)?;
        let m = &self.m;
        let result = reports(m, self.cfg.group.mask(), 0).and_then(|()| {
            self.cfg
                .group
                .nodes()
                .iter()
                .try_for_each(|n| node_control(m, n, 0, 0))
        });
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
}
