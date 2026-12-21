//! Exclusive coherent mesh PMU control. linux: arm_cmn_init_dtcs(),
//! arm_cmn_event_start(), arm_cmn_event_read(), arm_cmn_event_stop().
use crate::{
    Detected, Error, Event, Fault, Id, Invalid, Irq, IrqHandle, Kind, Node, Result,
    allocation::{Allocation, CYCLE, UNUSED},
    mesh::Mesh,
    regs::{
        CC_INIT, COUNTER_INIT, DT_DTC_CTL, DT_EN, DT_PMCCNTR, DT_PMCR, DT_PMOVSR_CLR, DTM_PMEVCNT,
        DTM_PMU_CONFIG, DTM_WP_CONFIG, DTM_WP_MASK, DTM_WP_VAL, OVERFLOWS, OVFL_INTR_EN, PMU_EN,
        PMU_EVENT_SEL, PMU_EVENT_SEL_HI, WP_STRIDE, global, read,
    },
    wire,
};
use hw::{Diag, Mmio, lifecycle::enter};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Aperture bound.
    Attached,
    /// Reading configuration and checking ownership.
    Discovering,
    /// Counting enabled.
    Running,
    /// DTC master gated, configuration retained.
    Paused,
    /// Stop before retrying.
    Failed,
    /// All reservations discarded.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Discovering => Handoff,
        Running => Running,
        Paused => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Host mapping, in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Complete mapped aperture size.
    pub bytes: u32,
    /// Configuration node offset.
    pub root: u32,
}

/// One owner of all PMU domains. N bounds discovered internal nodes
/// including XPs, D bounds trace monitors and E bounds pinned events.
/// At most 36 events can be active across the four hardware domains.
pub struct Controller<M, const N: usize, const D: usize, const E: usize> {
    m: M,
    config: Config,
    state: State,
    owned: bool,
    lost: bool,
    mesh: Mesh<N, D>,
    alloc: Allocation<D, E>,
}
const ENABLE: u32 = PMU_EN | OVFL_INTR_EN;
impl<M: Mmio, const N: usize, const D: usize, const E: usize> Controller<M, N, D, E> {
    /// Bind an aperture. No I/O.
    pub const fn new(m: M, config: Config) -> Self {
        Self {
            m,
            config,
            state: State::Attached,
            owned: false,
            lost: false,
            mesh: Mesh::new(),
            alloc: Allocation::new(),
        }
    }
    /// Current lifecycle stage.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Mapping supplied at construction.
    #[must_use]
    pub const fn config(&self) -> Config {
        self.config
    }
    /// Capabilities while attached to the PMU.
    pub const fn detected(&self) -> Option<Detected> {
        if self.owned {
            Some(self.mesh.detected)
        } else {
            None
        }
    }
    /// Crosspoints and internal devices, in discovery order.
    #[must_use]
    pub fn nodes(&self) -> &[Node] {
        if self.owned { self.mesh.nodes() } else { &[] }
    }
    fn ready(&self) -> Result<()> {
        if self.lost {
            return Err(Fault::Control.into());
        }
        if !matches!(self.state, State::Running | State::Paused) {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Gate the master DTC, then flush the posted write before touching
    /// counters. A lost write requires stop and fresh discovery.
    fn gate(&mut self, enable: bool) -> Result<()> {
        let pmcr = DT_PMCR.at(self.mesh.domains()[0].base as usize, 1);
        let value = if enable { ENABLE } else { 0 };
        self.m.write(pmcr, value);
        self.lost = true;
        if read(&self.m, pmcr)? & ENABLE != value {
            return Err(Fault::Control.into());
        }
        self.lost = false;
        Ok(())
    }
    fn failed(&mut self, h: &(impl Diag + ?Sized), e: Error) -> Error {
        enter(h, &mut self.state, State::Failed);
        e
    }
    fn disable_local(&self) {
        for t in self.mesh.monitors() {
            let base = t.base as usize;
            self.m.write(DTM_PMU_CONFIG.at(base, 1), 0);
            for n in 0..4 {
                self.m.write(DTM_WP_MASK.at(base, 1).at(n, WP_STRIDE), 0);
                self.m
                    .write(DTM_WP_VAL.at(base, 1).at(n, WP_STRIDE), u64::MAX);
            }
        }
    }
    fn initialize(&mut self) -> Result<()> {
        self.disable_local();
        for (i, d) in self.mesh.domains().iter().enumerate() {
            let b = d.base as usize;
            self.m.write(DT_DTC_CTL.at(b, 1), d.ctl | DT_EN);
            self.m
                .write(DT_PMCR.at(b, 1), if i == 0 { 0 } else { ENABLE });
            self.m.write(DT_PMCCNTR.at(b, 1), 0);
            self.m.write(DT_PMOVSR_CLR.at(b, 1), OVERFLOWS);
            if read(&self.m, DT_DTC_CTL.at(b, 1))? & DT_EN == 0
                || (i != 0 && read(&self.m, DT_PMCR.at(b, 1))? & ENABLE != ENABLE)
            {
                return Err(Fault::Control.into());
            }
        }
        self.gate(true)
    }
    /// Discover before any write. Reject a running PMU. After an error,
    /// call [Self::stop] to release any domains already acquired.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<Detected> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Discovering);
        self.mesh
            .discover(&self.m, self.config)
            .map_err(|e| self.failed(h, e))?;
        self.owned = true;
        self.initialize().map_err(|e| self.failed(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(self.mesh.detected)
    }
    /// Freeze all domains while keeping the allocation and its baseline.
    pub fn pause(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        self.gate(false).map_err(|e| self.failed(h, e))?;
        enter(h, &mut self.state, State::Paused);
        Ok(())
    }
    /// Resume a retained set of counters.
    pub fn resume(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        self.ready()?;
        if self.state != State::Paused {
            return Err(Invalid::State.into());
        }
        self.gate(true).map_err(|e| self.failed(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Program a new reservation or exclude an old one while frozen.
    fn program(&self, i: usize, add: bool) {
        let slot = self.alloc.slots[i];
        let exclude = if add { UNUSED } else { i as u8 };
        for (dtm, lanes) in self.mesh.monitors().iter().zip(&self.alloc.routes) {
            if !lanes.iter().any(|l| l.owner == i as u8) {
                continue;
            }
            for lane in lanes.iter().filter(|l| l.owner == i as u8) {
                let b = lane.base as usize;
                match slot.event {
                    Event::Node { selector, .. } => {
                        let (low, high) = self.alloc.selectors(lane.base, lanes, exclude);
                        if selector.filtered() {
                            self.m.write(PMU_EVENT_SEL_HI.at(b, 1), high);
                        }
                        self.m.write(PMU_EVENT_SEL.at(b, 1), low);
                    }
                    Event::Watch { watch, .. } => {
                        let n = watch.index() as usize;
                        let mask = DTM_WP_MASK.at(b, 1).at(n, WP_STRIDE);
                        let value = DTM_WP_VAL.at(b, 1).at(n, WP_STRIDE);
                        if add {
                            self.m.write(
                                DTM_WP_CONFIG.at(b, 1).at(n, WP_STRIDE),
                                watch.config().unwrap_or(0),
                            );
                            self.m.write(value, watch.value);
                            self.m.write(mask, watch.mask);
                        } else {
                            self.m.write(mask, 0);
                            self.m.write(value, u64::MAX);
                        }
                    }
                    Event::Cycles(_) => {}
                }
            }
            self.m.write(
                DTM_PMU_CONFIG.at(dtm.base as usize, 1),
                self.alloc.routing(*dtm, lanes, exclude),
            );
        }
        for (d, n) in self.mesh.domains().iter().zip(slot.global) {
            if n == UNUSED {
                continue;
            }
            if n == CYCLE {
                self.m.write(
                    DT_PMCCNTR.at(d.base as usize, 1),
                    if add { CC_INIT } else { 0 },
                );
            } else {
                self.m
                    .write(global(d.base, n), if add { COUNTER_INIT } else { 0 });
            }
            self.m.write(DT_PMOVSR_CLR.at(d.base as usize, 1), 1 << n);
        }
    }
    #[inline]
    fn local(&self, i: usize) -> u64 {
        let mut sum = 0;
        for (dtm, lanes) in self.mesh.monitors().iter().zip(&self.alloc.routes) {
            if !lanes.iter().any(|l| l.owner == i as u8) {
                continue;
            }
            let raw = self.m.read(DTM_PMEVCNT.at(dtm.base as usize, 1));
            for (j, lane) in lanes.iter().enumerate() {
                if lane.owner == i as u8 {
                    sum += (raw >> (16 * j)) & 0xffff;
                }
            }
        }
        sum
    }
    /// All-or-nothing allocation with a common start instant. Resource
    /// failures leave all existing events and MMIO untouched.
    pub fn reserve_group<const K: usize>(&mut self, events: [Event; K]) -> Result<[Id; K]> {
        self.ready()?;
        if K == 0 {
            return Err(Invalid::Event.into());
        }
        let mut ids = [Id::EMPTY; K];
        for (j, event) in events.into_iter().enumerate() {
            match self.alloc.reserve(&self.mesh, event) {
                Ok(id) => ids[j] = id,
                Err(err) => {
                    for id in &ids[..j] {
                        self.alloc.free(id.index());
                    }
                    return Err(err);
                }
            }
        }
        if let Err(e) = self.gate(false) {
            for id in ids {
                self.alloc.free(id.index());
            }
            return Err(e);
        }
        for id in ids {
            let i = id.index();
            self.program(i, true);
            self.alloc.slots[i].previous = self.local(i);
        }
        self.gate(self.state == State::Running)?;
        Ok(ids)
    }
    /// Pin one event until [Self::release].
    pub fn reserve(&mut self, event: Event) -> Result<Id> {
        Ok(self.reserve_group([event])?[0])
    }
    #[inline]
    fn capture(&mut self, i: usize) -> u64 {
        let now = self.local(i);
        let slot = &mut self.alloc.slots[i];
        let mut delta = now.wrapping_sub(slot.previous);
        for (d, n) in self.mesh.domains().iter().zip(slot.global) {
            if n == UNUSED {
                continue;
            }
            if n == CYCLE {
                let counter = DT_PMCCNTR.at(d.base as usize, 1);
                delta = wire::cycles(self.m.read(counter));
                self.m.write(counter, CC_INIT);
            } else {
                let counter = global(d.base, n);
                delta = delta.wrapping_add(wire::carries(self.m.read(counter)));
                self.m.write(counter, COUNTER_INIT);
            }
        }
        slot.previous = now;
        slot.total = slot.total.wrapping_add(delta);
        slot.total
    }
    /// Read cumulative counts under a single global freeze. Counts are
    /// modulo 2^64. All-ones counter payloads are ordinary values.
    #[inline]
    pub fn snapshot<const K: usize>(&mut self, ids: [Id; K]) -> Result<[u64; K]> {
        self.ready()?;
        for id in ids {
            self.alloc.validate(id)?;
        }
        self.gate(false)?;
        let totals = ids.map(|id| self.capture(id.index()));
        self.gate(self.state == State::Running)?;
        Ok(totals)
    }
    /// Read one cumulative count.
    #[inline]
    pub fn read(&mut self, id: Id) -> Result<u64> {
        Ok(self.snapshot([id])?[0])
    }
    /// Capture the final count before releasing all associated resources.
    pub fn release(&mut self, id: Id) -> Result<u64> {
        self.ready()?;
        let i = self.alloc.validate(id)?;
        self.gate(false)?;
        let total = self.capture(i);
        self.program(i, false);
        self.gate(self.state == State::Running)?;
        self.alloc.free(i);
        Ok(total)
    }
    /// Clone only the overflow register capability.
    pub fn irq_handle(&self) -> Result<IrqHandle<M>>
    where
        M: Clone,
    {
        self.ready()?;
        Ok(IrqHandle::new(self.m.clone(), self.mesh.domains()))
    }
    /// Collect and reload each affected measurement once. Repeated or
    /// stale notifications cannot add a second copy of an old count.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Result<usize> {
        self.ready()?;
        if irq.empty() {
            return Ok(0);
        }
        self.gate(false)?;
        let mut handled = 0;
        for i in 0..E {
            if irq.pending(self.alloc.slots[i].global) {
                self.capture(i);
                handled += 1;
            }
        }
        self.gate(self.state == State::Running)?;
        Ok(handled)
    }
    fn quiesce(&mut self) -> Result<()> {
        self.gate(false)?;
        self.disable_local();
        for (lanes, _) in self.alloc.routes.iter().zip(self.mesh.monitors()) {
            for l in lanes.iter().filter(|l| l.owner != UNUSED) {
                if let Event::Node { selector, .. } = self.alloc.slots[l.owner as usize].event {
                    self.m.write(PMU_EVENT_SEL.at(l.base as usize, 1), 0);
                    if selector.filtered() {
                        self.m.write(PMU_EVENT_SEL_HI.at(l.base as usize, 1), 0);
                    }
                }
            }
        }
        for d in self.mesh.domains().iter().rev() {
            let base = d.base as usize;
            self.m.write(DT_PMCR.at(base, 1), d.pmcr);
            self.m.write(DT_PMOVSR_CLR.at(base, 1), OVERFLOWS);
            self.m.write(DT_DTC_CTL.at(base, 1), d.ctl);
            if read(&self.m, DT_PMCR.at(base, 1))? & PMU_EN != 0 {
                return Err(Fault::Control.into());
            }
        }
        Ok(())
    }
    /// Invalidate outstanding handles, disable the owned PMU and restore
    /// the debug control registers. Safe after failed discovery.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.owned {
            self.quiesce().map_err(|e| self.failed(h, e))?;
            self.owned = false;
            self.alloc.clear();
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
/// Compact selector for shared perf groups. The high byte of a raw
/// event is the node type, the low byte its event ID. Type 3 with ID
/// zero selects cycles. Use [Controller::reserve] for full-width types.
impl<M: Mmio, const N: usize, const D: usize, const E: usize> perf::Counters
    for Controller<M, N, D, E>
{
    type Id = Id;
    type Error = Error;
    fn open(&mut self, event: perf::Event) -> Result<Id> {
        let perf::Event::Raw(raw) = event else {
            return Err(Invalid::Event.into());
        };
        self.reserve(if raw == 0x300 {
            Event::Cycles(None)
        } else {
            Event::all(Kind::parse(raw >> 8), raw as u8)
        })
    }
    #[inline]
    fn read(&mut self, id: Id) -> Result<u64> {
        Controller::read(self, id)
    }
    fn close(&mut self, id: Id) -> Result<()> {
        self.release(id).map(|_| ())
    }
}
