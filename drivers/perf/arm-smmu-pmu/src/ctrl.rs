//! The programmable counters.
use crate::{
    Error, Fault, Invalid, Layout, Result, Unsupported,
    regs::{
        CONFIG, CONTROL, COUNTER, COUNTER_WIDE, ENABLE_CLEAR, ENABLE_SET, EVENT, EVENTS, GROUP,
        GROUP_ENABLE, GROUP_FILTER, IRQ_CLEAR, IRQ_SET, OVERFLOW, OVERFLOW_CLEAR, STREAM, WINDOW,
    },
    wire::{MAX, START},
};
use hw::{Diag, Mmio, lifecycle::enter};

/// Where the counters are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Not started, or stopped.
    Off,
    /// Counting whatever is open.
    Running,
    /// Counts saved. The SMMU may lose power.
    Paused,
}
hw::staged! {
    State {
        Off => Attached,
        Running => Running,
        Paused => Configured,
    }
}
/// An open event. Not valid after its close, or a stop.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Id {
    index: u8,
    serial: u32,
}
impl Id {
    /// Number of the hardware counter.
    pub const fn index(self) -> u8 {
        self.index
    }
}
#[derive(Clone, Copy)]
struct Slot {
    serial: u32,
    event: u16,
    filter: Option<u32>,
    previous: u64,
    total: u64,
}
/// The counters of one SMMU.
pub struct Controller<M> {
    m: M,
    irq: bool,
    layout: Option<Layout>,
    events: u32,
    slots: [Option<Slot>; MAX],
    serial: u32,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Bind the first window of `bytes`. With `irq` an overflow raises
    /// the interrupt, and the handler calls [`Self::service`]. No I/O.
    pub fn new(m: M, bytes: usize, irq: bool) -> Result<Self> {
        if bytes < WINDOW {
            return Err(Invalid::Window.into());
        }
        Ok(Self {
            m,
            irq,
            layout: None,
            events: 0,
            slots: [None; MAX],
            serial: 0,
            state: State::Off,
        })
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Number and size of the counters, known after the start.
    pub const fn layout(&self) -> Option<Layout> {
        self.layout
    }
    /// Whether the SMMU counts an event. linux: smmu_pmu_event_init.
    pub const fn supports(&self, event: u16) -> bool {
        event < 32 && self.events >> event & 1 != 0
    }
    /// Learn the layout, turn all counters off and the unit on. The SMMU
    /// must have power until [`Self::pause`] or [`Self::stop`].
    /// linux: smmu_pmu_probe, smmu_pmu_reset, smmu_pmu_enable.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Off {
            return Err(Invalid::State.into());
        }
        let layout = Layout::parse(self.config()?)?;
        self.events = self.m.read(EVENTS);
        self.layout = Some(layout);
        self.reset(layout);
        self.m.write(CONTROL, 1);
        self.confirm(layout)?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Count an event of one group, which is one translation buffer unit.
    /// The filter is the raw stream match register and applies to the whole
    /// group, so events with different filters cannot share a group.
    /// linux: smmu_pmu_event_add, smmu_pmu_event_start.
    pub fn open(&mut self, event: u16, group: u8, filter: Option<u32>) -> Result<Id> {
        let layout = self.running()?;
        if !self.supports(event) {
            return Err(Unsupported::Event(event).into());
        }
        if group >= layout.groups {
            return Err(Invalid::Group(group).into());
        }
        let first = usize::from(group * layout.per_group());
        let range = first..first + usize::from(layout.per_group());
        if self.slots[range.clone()]
            .iter()
            .flatten()
            .any(|s| s.filter != filter)
        {
            return Err(Invalid::Filter.into());
        }
        let index = range
            .into_iter()
            .find(|&i| self.slots[i].is_none())
            .ok_or(Invalid::Full)?;
        self.serial = self.serial.wrapping_add(1);
        let slot = Slot {
            serial: self.serial,
            event,
            filter,
            previous: START,
            total: 0,
        };
        self.program(layout, index, &slot);
        self.confirm(layout)?;
        self.slots[index] = Some(slot);
        Ok(Id {
            index: index as u8,
            serial: slot.serial,
        })
    }
    /// Events since the open. Without an interrupt every counter must be
    /// read, here or with [`Self::poll`], before it can wrap.
    /// linux: smmu_pmu_event_read.
    pub fn read(&mut self, id: Id) -> Result<u64> {
        let slot = self.slot(id)?;
        if self.state == State::Paused {
            return Ok(slot.total);
        }
        let layout = self.running()?;
        self.fold(layout, usize::from(id.index))
    }
    /// Bring all totals up to date.
    pub fn poll(&mut self) -> Result<()> {
        let layout = self.running()?;
        for i in 0..MAX {
            if self.slots[i].is_some() {
                self.fold(layout, i)?;
            }
        }
        Ok(())
    }
    /// Handle the overflow interrupt. False if it was not from here. Events
    /// between reading and reloading a counter are lost, as in Linux.
    /// linux: smmu_pmu_handle_irq.
    pub fn service(&mut self) -> Result<bool> {
        let layout = self.running()?;
        let raised = self.m.read(OVERFLOW);
        if raised == u32::MAX {
            self.confirm(layout)?;
        }
        let mut raised = raised & layout.present();
        if raised == 0 {
            return Ok(false);
        }
        self.m.write(OVERFLOW_CLEAR, raised);
        while raised != 0 {
            let i = raised.trailing_zeros() as usize;
            raised &= raised - 1;
            if self.slots[i].is_some() {
                self.fold(layout, i)?;
                self.load(layout, i);
                if let Some(s) = &mut self.slots[i] {
                    s.previous = START;
                }
            }
        }
        Ok(true)
    }
    /// Stop counting an event and return its total. The other events of
    /// the group go on, unlike in Linux. After an error the event is still
    /// open. linux: smmu_pmu_event_stop, smmu_pmu_event_del.
    pub fn close(&mut self, id: Id) -> Result<u64> {
        let total = self.slot(id)?.total;
        let index = usize::from(id.index);
        if self.state == State::Paused {
            self.slots[index] = None;
            return Ok(total);
        }
        let layout = self.running()?;
        self.m.write(IRQ_CLEAR, 1 << index);
        self.m.write(ENABLE_CLEAR, 1 << index);
        let total = self.fold(layout, index)?;
        let group = index / usize::from(layout.per_group());
        let first = group * usize::from(layout.per_group());
        let mut others = first..first + usize::from(layout.per_group());
        if !others.any(|i| i != index && self.slots[i].is_some()) {
            self.m.write(GROUP.at(group, 4), 0);
        }
        self.confirm(layout)?;
        self.slots[index] = None;
        Ok(total)
    }
    /// Save all totals and turn the counters off, before the SMMU loses
    /// power.
    pub fn pause(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let layout = self.running()?;
        self.m.write(CONTROL, 0);
        self.poll()?;
        self.confirm(layout)?;
        enter(h, &mut self.state, State::Paused);
        Ok(())
    }
    /// Program all open events again.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let (State::Paused, Some(layout)) = (self.state, self.layout) else {
            return Err(Invalid::State.into());
        };
        self.confirm(layout)?;
        self.reset(layout);
        for i in 0..MAX {
            if let Some(slot) = &mut self.slots[i] {
                slot.previous = START;
                let slot = *slot;
                self.program(layout, i, &slot);
            }
        }
        self.m.write(CONTROL, 1);
        self.confirm(layout)?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Turn everything off and close all events.
    /// linux: smmu_pmu_shutdown, smmu_pmu_reset.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if let (State::Running, Some(layout)) = (self.state, self.layout) {
            self.reset(layout);
            self.confirm(layout)?;
        }
        self.slots = [None; MAX];
        enter(h, &mut self.state, State::Off);
        Ok(())
    }
    /// The SMMU lost power without a [`Self::pause`]. The totals of the last
    /// readings remain, and [`Self::resume`] goes on from them.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        if self.state == State::Running {
            enter(h, &mut self.state, State::Paused);
        }
    }
    fn running(&self) -> Result<Layout> {
        match (self.state, self.layout) {
            (State::Running, Some(l)) => Ok(l),
            _ => Err(Invalid::State.into()),
        }
    }
    fn slot(&self, id: Id) -> Result<Slot> {
        self.slots[usize::from(id.index)]
            .filter(|s| s.serial == id.serial)
            .ok_or_else(|| Invalid::Id.into())
    }
    fn config(&self) -> Result<u32> {
        match self.m.read(CONFIG) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    /// The unit is still there. This also completes the writes before it.
    fn confirm(&self, layout: Layout) -> Result<()> {
        let now = self.config()?;
        if now != layout.raw {
            return Err(Fault::Changed(now).into());
        }
        Ok(())
    }
    fn reset(&self, layout: Layout) {
        let all = layout.present();
        self.m.write(CONTROL, 0);
        self.m.write(ENABLE_CLEAR, all);
        self.m.write(IRQ_CLEAR, all);
        self.m.write(OVERFLOW_CLEAR, all);
        for group in 0..layout.groups {
            self.m.write(GROUP.at(usize::from(group), 4), 0);
        }
    }
    fn load(&self, layout: Layout, index: usize) {
        if layout.narrow() {
            self.m.write(COUNTER.at(index, 4), START as u32);
        } else {
            self.m.write(COUNTER_WIDE.at(index, 8), START);
        }
    }
    fn program(&self, layout: Layout, index: usize, slot: &Slot) {
        let group = index / usize::from(layout.per_group());
        self.load(layout, index);
        self.m.write(EVENT.at(index, 4), u32::from(slot.event));
        self.m
            .write(STREAM.at(group, 4), slot.filter.unwrap_or(u32::MAX));
        // Linux writes the filter bit alone, which takes the enable away.
        let filter = if slot.filter.is_some() {
            GROUP_FILTER
        } else {
            0
        };
        self.m.write(GROUP.at(group, 4), GROUP_ENABLE | filter);
        self.m.write(OVERFLOW_CLEAR, 1 << index);
        if self.irq {
            self.m.write(IRQ_SET, 1 << index);
        }
        self.m.write(ENABLE_SET, 1 << index);
    }
    fn fold(&mut self, layout: Layout, index: usize) -> Result<u64> {
        let (now, ones) = if layout.narrow() {
            let v = self.m.read(COUNTER.at(index, 4));
            (u64::from(v), v == u32::MAX)
        } else {
            let v = self.m.read(COUNTER_WIDE.at(index, 8));
            (v, v == u64::MAX)
        };
        if ones {
            // A counter may well stand there.
            self.confirm(layout)?;
        }
        let slot = self.slots[index].as_mut().ok_or(Invalid::Id)?;
        slot.total = slot.total.wrapping_add(layout.delta(slot.previous, now));
        slot.previous = now & layout.mask();
        Ok(slot.total)
    }
}
