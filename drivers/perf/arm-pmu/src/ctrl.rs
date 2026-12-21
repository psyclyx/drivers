//! Bank ownership, overflow handling and pinned counts.
use crate::{
    Access, Detected, Event, Fault, Invalid, Layout, Result, Unit,
    regs::{PMSWINC_EL0, SW_INCR, amevcntr0},
    sysreg::Bank,
};
use hw::{Diag, lifecycle::enter};
use perf::{Activity, Counters};
/// Coherent chained-read limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Maximum low-half samples before reporting an unstable pair.
    pub pair: u8,
}

impl Retries {
    /// Normal reads finish in one sample. Allow for a concurrent low wrap.
    pub const LINUX: Self = Self { pair: 3 };
}
/// Per-bank handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Counter bank.
    pub unit: Unit,
    /// Route cycle events to programmable counters.
    pub avoid_cycle: bool,
    /// Discover firmware-enabled architectural activity counters.
    pub activity: bool,
    /// Coherent sample limits.
    pub retries: Retries,
}

impl Config {
    /// AArch64 core with optional AMU.
    pub const CORE: Self = Self {
        unit: Unit::Core,
        avoid_cycle: false,
        activity: true,
        retries: Retries::LINUX,
    };
    /// DynamIQ shared cluster.
    pub const DSU: Self = Self {
        unit: Unit::Dsu,
        activity: false,
        ..Self::CORE
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Register access bound.
    Attached,
    /// Probe or reset pending.
    Starting,
    /// Events may be scheduled and sampled.
    Running,
    /// Stopping counters for low power.
    Pausing,
    /// Retained software totals.
    Paused,
    /// Replaying the retained assignments.
    Restoring,
    /// Quiesce and invalidate outstanding handles.
    Stopping,
    /// Counters and interrupts disabled.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Pausing => Handoff,
        Paused => Stopped,
        Restoring => Handoff,
        Stopping => Handoff,
        Stopped => Stopped,
    }
}
/// Cookie local to one controller. Invalid after removal or stop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Token {
    index: u8,
    serial: u64,
}
impl Token {
    /// Hardware index for overflow reporting.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.index
    }
}
/// A pinned hardware selector or read-only activity monitor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Id {
    /// Physical event.
    Counter(Token),
    /// Shared group zero monitor.
    Activity(Activity),
}
/// Plain overflow flags after acknowledgement.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Irq(pub u32);
/// Events serviced at this interrupt, indexed by high counter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report {
    /// Totals refreshed and counter reloaded.
    pub updated: u32,
    /// Events with one or more completed sample periods.
    pub sampled: u32,
}

/// Transport and mask for a per-CPU PPI or shared cluster SPI.
#[derive(Clone)]
pub struct IrqHandle<S> {
    bank: Bank<S>,
    mask: u32,
}
impl<S: Access> IrqHandle<S> {
    /// Read and write back PMOVSCLR. No selector access or queue mutation.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        self.bank.ack(self.mask).map(Irq)
    }
}
#[derive(Clone, Copy)]
struct Counter {
    serial: u64,
    layout: Layout,
    event: Event,
    total: u64,
    mark: u64,
    previous: u64,
}
impl Counter {
    fn new(serial: u64, layout: Layout, event: Event) -> Self {
        let previous = layout.period(event).wrapping_neg() & layout.mask();
        Self {
            serial,
            layout,
            event,
            total: 0,
            mark: 0,
            previous,
        }
    }
    #[inline]
    fn observe(&mut self, raw: u64) -> u64 {
        self.total = self
            .total
            .wrapping_add(self.layout.delta(raw, self.previous));
        self.previous = raw;
        self.total
    }
    /// Carry the excess events into the next sampling period. Counting
    /// events use the half-range interrupt only for width extension.
    fn reload(&mut self) -> bool {
        let mut left = self.layout.period(self.event);
        let mut completed = false;
        if self.event.period.is_some() {
            let elapsed = self.total.wrapping_sub(self.mark);
            let excess = elapsed % left;
            completed = elapsed >= left;
            self.mark = self.total.wrapping_sub(excess);
            left -= excess;
        }
        self.previous = left.wrapping_neg() & self.layout.mask();
        completed
    }
}
#[derive(Clone, Copy)]
struct Service {
    irq: Irq,
    pending: u32,
    report: Report,
}
/// One exclusive PMU owner. Each index maps to a physical counter,
/// with paired events represented by the higher index only.
pub struct Controller<S> {
    cfg: Config,
    bank: Bank<S>,
    state: State,
    detected: Option<Detected>,
    slots: [Option<Counter>; 32],
    used: u32,
    uncommitted: u32,
    serial: u64,
    service: Option<Service>,
}
impl<S: Access> Controller<S> {
    /// Bind one register bank. No access until [Self::start].
    pub const fn new(port: S, cfg: Config) -> Self {
        Self {
            cfg,
            bank: Bank {
                port,
                unit: cfg.unit,
            },
            state: State::Attached,
            detected: None,
            slots: [None; 32],
            used: 0,
            uncommitted: 0,
            serial: 0,
            service: None,
        }
    }
    /// Lifecycle phase.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Discovered capabilities.
    #[must_use]
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// Assigned bits, including high and low halves of a chain.
    #[must_use]
    pub const fn used(&self) -> u32 {
        self.used
    }
    /// Return the underlying register transport.
    pub fn into_inner(self) -> S {
        self.bank.port
    }
    /// Probe widths, clear prior counts and disable EL0 PMU access.
    /// Exclusive access is required, including during retries.
    pub fn start(&mut self, h: &impl Diag) -> Result<Detected> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Starting
        ) {
            return Err(Invalid::State.into());
        }
        if self.cfg.retries.pair == 0 {
            return Err(Invalid::Config.into());
        }
        enter(h, &mut self.state, State::Starting);
        let caps = self.bank.probe(self.cfg.activity)?;
        self.detected = Some(caps);
        self.bank.reset(caps)?;
        self.bank.switch(true)?;
        enter(h, &mut self.state, State::Running);
        Ok(caps)
    }
    #[inline]
    fn ready(&self) -> Result<Detected> {
        if self.state != State::Running || self.service.is_some() {
            return Err(Invalid::State.into());
        }
        self.detected.ok_or(Invalid::State.into())
    }
    /// Borrow a transport clone for the interrupt handler.
    pub fn irq_handle(&self) -> Result<IrqHandle<S>>
    where
        S: Clone,
    {
        let mask = self.ready()?.mask();
        Ok(IrqHandle {
            bank: self.bank.clone(),
            mask,
        })
    }
    /// Complete an interrupted event installation by disabling both
    /// halves before reusing them. Implicit in add, pause and stop.
    fn cleanup(&mut self) -> Result<()> {
        if self.uncommitted != 0 {
            self.bank.disable(self.uncommitted)?;
            self.uncommitted = 0;
        }
        Ok(())
    }
    /// Reserve and start one event. Interrupts route to the high counter
    /// for a 64-bit chain. A failed install cannot leak an assigned slot.
    pub fn add(&mut self, event: Event) -> Result<Token> {
        let caps = self.ready()?;
        self.cleanup()?;
        let layout = caps.allocate(self.used, event, self.cfg.avoid_cycle)?;
        let serial = self.serial.checked_add(1).ok_or(Fault::Overflow)?;
        let counter = Counter::new(serial, layout, event);
        self.uncommitted = layout.bits();
        if let Err(e) = self.bank.program(layout, event, counter.previous) {
            self.cleanup()?;
            return Err(e);
        }
        self.uncommitted = 0;
        self.serial = serial;
        self.used |= layout.bits();
        self.slots[layout.index() as usize] = Some(counter);
        Ok(Token {
            index: layout.index(),
            serial,
        })
    }
    fn counter(&self, token: Token) -> Result<Counter> {
        self.slots[token.index as usize]
            .filter(|c| c.serial == token.serial)
            .ok_or(Invalid::Stale.into())
    }
    /// Read back the physical assignment of a live token.
    pub fn layout(&self, token: Token) -> Result<Layout> {
        Ok(self.counter(token)?.layout)
    }
    /// Refresh a cumulative total. Reading during a paused interval
    /// returns the retained software count without accessing hardware.
    #[inline]
    pub fn read(&mut self, token: Token) -> Result<u64> {
        let counter = self.counter(token)?;
        if self.state == State::Paused {
            return Ok(counter.total);
        }
        self.ready()?;
        self.capture(token.index)
    }
    #[inline]
    fn capture(&mut self, index: u8) -> Result<u64> {
        let slot = self.slots[index as usize].as_mut().ok_or(Invalid::Stale)?;
        let raw = self.bank.count(slot.layout, self.cfg.retries.pair)?;
        Ok(slot.observe(raw))
    }
    /// Generate one software increment in a matching CPU event.
    #[inline]
    pub fn increment(&self, token: Token) -> Result<()> {
        self.ready()?;
        let counter = self.counter(token)?;
        if self.cfg.unit != Unit::Core || counter.event.code != SW_INCR {
            return Err(Invalid::Increment.into());
        }
        self.bank.write(PMSWINC_EL0, 1 << counter.layout.low())
    }
    /// Return a firmware-managed activity counter without altering it.
    #[inline]
    pub fn activity(&self, id: Activity) -> Result<u64> {
        if self.ready()?.activity & (1 << id as u8) == 0 {
            return Err(Invalid::Activity.into());
        }
        self.bank.read(amevcntr0(id))
    }
    /// Stop and unbind one event, returning its final total.
    pub fn remove(&mut self, token: Token) -> Result<u64> {
        let slot = self.counter(token)?;
        let total = if self.state == State::Paused {
            slot.total
        } else {
            self.ready()?;
            self.bank.disable(slot.layout.bits())?;
            self.capture(token.index)?
        };
        self.slots[token.index as usize] = None;
        self.used &= !slot.layout.bits();
        Ok(total)
    }

    /// Process one acknowledged snapshot with counting stopped. If a
    /// register operation fails, retry with the original [Irq]. A partial
    /// reload is replayed without counting the same overflow twice.
    /// linux: armv8pmu_handle_irq, dsu_pmu_handle_irq.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Result<Report> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let active = self.service.get_or_insert(Service {
            irq,
            pending: irq.0 & self.used,
            report: Report::default(),
        });
        if active.irq != irq {
            return Err(Invalid::State.into());
        }
        if active.pending == 0 && active.report.updated == 0 {
            self.service = None;
            return Ok(Report::default());
        }
        self.bank.switch(false)?;
        while active.pending != 0 {
            let index = active.pending.trailing_zeros() as usize;
            let flag = 1 << index;
            if let Some(slot) = self.slots[index].as_mut() {
                if active.report.updated & flag == 0 {
                    let raw = self.bank.count(slot.layout, self.cfg.retries.pair)?;
                    slot.observe(raw);
                    if slot.reload() {
                        active.report.sampled |= flag;
                    }
                    active.report.updated |= flag;
                }
                self.bank.load(slot.layout, slot.previous)?;
            }
            active.pending &= !flag;
        }
        self.bank.switch(true)?;
        let report = active.report;
        self.service = None;
        Ok(report)
    }
    /// Stop for CPU power down or hotplug. Preserve assignments, event
    /// totals and partially elapsed sample periods. Drain IRQ work first.
    pub fn pause(&mut self, h: &impl Diag) -> Result<()> {
        if self.state == State::Running {
            self.ready()?;
            enter(h, &mut self.state, State::Pausing);
        } else if self.state != State::Pausing {
            return Err(Invalid::State.into());
        }
        self.bank.switch(false)?;
        self.cleanup()?;
        for slot in self.slots.iter_mut().flatten() {
            let raw = self.bank.count(slot.layout, self.cfg.retries.pair)?;
            slot.observe(raw);
        }
        self.bank.disable(self.used)?;
        enter(h, &mut self.state, State::Paused);
        Ok(())
    }
    /// Replay the pinned configuration on the same bank. A DSU may
    /// migrate to another attached CPU. Its capabilities must agree.
    pub fn resume(&mut self, h: &impl Diag) -> Result<()> {
        if !matches!(self.state, State::Paused | State::Restoring) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Restoring);
        let caps = self.bank.probe(self.cfg.activity)?;
        if self.detected != Some(caps) {
            return Err(Fault::Changed.into());
        }
        self.bank.reset(caps)?;
        for slot in self.slots.iter_mut().flatten() {
            slot.reload();
            self.bank.program(slot.layout, slot.event, slot.previous)?;
        }
        self.bank.switch(true)?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Quiesce the entire bank and invalidate handles. A failed stop
    /// retains the assignments and may be retried.
    pub fn stop(&mut self, h: &impl Diag) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        let caps = self.detected.ok_or(Invalid::State)?;
        enter(h, &mut self.state, State::Stopping);
        self.bank.switch(false)?;
        self.bank.disable(caps.mask())?;
        self.slots.fill(None);
        self.used = 0;
        self.uncommitted = 0;
        self.service = None;
        self.detected = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<S: Access> Counters for Controller<S> {
    type Id = Id;
    type Error = crate::Error;
    fn open(&mut self, event: perf::Event) -> Result<Id> {
        match event {
            perf::Event::Raw(code) => self.add(Event::raw(code)).map(Id::Counter),
            perf::Event::Activity(id) => {
                if self.ready()?.activity & (1 << id as u8) == 0 {
                    return Err(Invalid::Activity.into());
                }
                Ok(Id::Activity(id))
            }
        }
    }
    #[inline]
    fn read(&mut self, id: Id) -> Result<u64> {
        match id {
            Id::Counter(t) => self.read(t),
            Id::Activity(a) => self.activity(a),
        }
    }
    fn close(&mut self, id: Id) -> Result<()> {
        if let Id::Counter(t) = id {
            self.remove(t)?;
        }
        Ok(())
    }
}

impl<S: Access> perf::Pinned for Controller<S> {
    #[inline]
    fn physical(&self, id: Id) -> Result<perf::Physical> {
        self.ready()?;
        let Id::Counter(token) = id else {
            return Err(crate::Unsupported::Event.into());
        };
        let layout = self.layout(token)?;
        if self.cfg.unit != Unit::Core || layout.paired() || layout.index() == crate::regs::CYCLE {
            return Err(crate::Unsupported::Event.into());
        }
        let raw = self.bank.count(layout, self.cfg.retries.pair)?;
        Ok(perf::Physical {
            index: layout.index(),
            raw,
        })
    }
}
