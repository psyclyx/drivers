//! All-or-nothing reservations of event signals, local DTM lanes and
//! global DTC counters. linux: arm_cmn_validate_group(), arm_cmn_event_add().
use crate::{
    Event, Invalid, Kind, Node, Result, Unsupported,
    mesh::{Dtm, Mesh},
    regs::DOMAINS,
    wire,
};

/// Measurement cookie scoped to one controller. Reused slots receive a
/// fresh generation, including across a restart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id {
    slot: u8,
    generation: u64,
}
impl Id {
    pub(crate) const EMPTY: Self = Self {
        slot: UNUSED,
        generation: 0,
    };
    pub(crate) const fn index(self) -> usize {
        self.slot as usize
    }
}
pub(crate) const UNUSED: u8 = u8::MAX;
pub(crate) const CYCLE: u8 = 8;

#[derive(Clone, Copy)]
pub(crate) struct Measurement {
    pub generation: u64,
    pub event: Event,
    pub global: [u8; DOMAINS],
    pub previous: u64,
    pub total: u64,
}
impl Measurement {
    const EMPTY: Self = Self {
        generation: 0,
        event: Event::Cycles(None),
        global: [UNUSED; DOMAINS],
        previous: 0,
        total: 0,
    };
    fn claim(&mut self, occupied: &mut [u16; DOMAINS], domain: u8) -> Result<()> {
        let i = domain as usize;
        if self.global[i] == UNUSED {
            let slot = (!occupied[i] & 0xff).trailing_zeros();
            if slot >= 8 {
                return Err(Invalid::Busy.into());
            }
            occupied[i] |= 1 << slot;
            self.global[i] = slot as u8;
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Lane {
    pub owner: u8,
    pub input: u8,
    /// Selector bank for an event, DTM base for a watchpoint.
    pub base: u32,
}
impl Lane {
    const EMPTY: Self = Self {
        owner: UNUSED,
        input: 0,
        base: 0,
    };
}
/// Check the shared register fields of another measurement on this DTM.
pub(crate) fn compatible(a: Event, b: Event, same_bank: bool) -> bool {
    match (a, b) {
        (Event::Watch { watch: x, .. }, Event::Watch { watch: y, .. }) => {
            x.index() != y.index() && (x.index() != (y.index() ^ 1) || x.combine == y.combine)
        }
        (Event::Node { selector: x, .. }, Event::Node { selector: y, .. }) => {
            !same_bank || !x.filtered() || !y.filtered() || x.occupancy == y.occupancy
        }
        _ => true,
    }
}
#[derive(Clone, Copy)]
struct Signal {
    dtm: usize,
    domain: u8,
    base: u32,
    input: u8,
}
impl Signal {
    fn select(n: Node, event: Event, multi: bool) -> Option<Self> {
        let mut signal = Self {
            dtm: n.monitor as usize,
            domain: n.domain,
            base: n.base,
            input: 4,
        };
        match event {
            Event::Cycles(_) => return None,
            Event::Watch { watch, node } => {
                if n.info.kind != Kind::Xp
                    || node.is_some_and(|id| id != n.info.id)
                    || n.ports & (1 << watch.port) == 0
                {
                    return None;
                }
                if multi {
                    signal.dtm += usize::from(watch.port / 2);
                    signal.base += u32::from(watch.port / 2) * crate::regs::DTM_OFFSET;
                }
                signal.input = watch.index();
            }
            Event::Node { selector, node } => {
                if node.is_some_and(|id| id != n.info.id) {
                    return None;
                }
                signal.base += n.bank(selector.kind)?;
                if selector.kind == Kind::Xp {
                    let interface = (selector.event >> 2) & 7;
                    if interface >= 4 && n.ports & (1 << (interface - 4)) == 0 {
                        return None;
                    }
                } else {
                    signal.input = wire::input(n.port, n.device, multi)?;
                }
            }
        }
        Some(signal)
    }
}
pub(crate) struct Allocation<const D: usize, const E: usize> {
    next: u64,
    used: [u16; DOMAINS],
    pub slots: [Measurement; E],
    pub routes: [[Lane; 4]; D],
}
impl<const D: usize, const E: usize> Allocation<D, E> {
    pub(crate) const fn new() -> Self {
        Self {
            next: 1,
            used: [0; DOMAINS],
            slots: [Measurement::EMPTY; E],
            routes: [[Lane::EMPTY; 4]; D],
        }
    }
    pub(crate) fn clear(&mut self) {
        self.used.fill(0);
        self.slots.fill(Measurement::EMPTY);
        self.routes.fill([Lane::EMPTY; 4]);
    }
    pub(crate) fn validate(&self, id: Id) -> Result<usize> {
        let i = id.index();
        if self
            .slots
            .get(i)
            .is_some_and(|s| s.generation == id.generation && s.generation != 0)
        {
            Ok(i)
        } else {
            Err(Invalid::Handle.into())
        }
    }
    pub(crate) fn free(&mut self, i: usize) {
        for lanes in &mut self.routes {
            for lane in lanes {
                if lane.owner == i as u8 {
                    *lane = Lane::EMPTY;
                }
            }
        }
        for (domain, n) in self.slots[i].global.iter().copied().enumerate() {
            if n != UNUSED {
                self.used[domain] &= !(1 << n);
            }
        }
        self.slots[i] = Measurement::EMPTY;
    }
    pub(crate) fn reserve<const N: usize>(
        &mut self,
        mesh: &Mesh<N, D>,
        event: Event,
    ) -> Result<Id> {
        event.validate()?;
        if let Event::Node { selector, .. } = event
            && !mesh.detected.visible(selector)
        {
            return Err(Unsupported::Port.into());
        }
        let i = self
            .slots
            .iter()
            .take(DOMAINS * 9)
            .position(|s| s.generation == 0)
            .ok_or(Invalid::Busy)?;
        let id = Id {
            slot: i as u8,
            generation: self.next,
        };
        self.slots[i] = Measurement {
            generation: self.next,
            event,
            ..Measurement::EMPTY
        };
        if let Err(e) = self.install(mesh, event, i) {
            self.free(i);
            return Err(e);
        }
        self.next = self.next.wrapping_add(1).max(1);
        Ok(id)
    }
    fn install<const N: usize>(&mut self, mesh: &Mesh<N, D>, event: Event, i: usize) -> Result<()> {
        if let Event::Cycles(domain) = event {
            if domain.is_some_and(|d| d >= mesh.detected.domains) {
                return Err(Invalid::Domain.into());
            }
            for j in 0..mesh.domains().len() {
                if domain.is_none_or(|d| d as usize == j) && self.used[j] & (1 << CYCLE) == 0 {
                    self.slots[i].global[j] = CYCLE;
                    self.used[j] |= 1 << CYCLE;
                    return Ok(());
                }
            }
            return Err(Invalid::Busy.into());
        }
        let mut found = false;
        for n in mesh.nodes() {
            let Some(signal) = Signal::select(*n, event, mesh.detected.multi) else {
                continue;
            };
            found = true;
            let lanes = &mut self.routes[signal.dtm];
            for lane in lanes.iter().filter(|l| l.owner != UNUSED) {
                let other = self.slots[lane.owner as usize].event;
                if !compatible(other, event, lane.base == signal.base) {
                    return Err(Invalid::Busy.into());
                }
            }
            let lane = lanes
                .iter()
                .position(|l| l.owner == UNUSED)
                .ok_or(Invalid::Busy)?;
            self.slots[i].claim(&mut self.used, signal.domain)?;
            let input = if signal.input < 4 {
                signal.input
            } else {
                signal.input + lane as u8
            };
            lanes[lane] = Lane {
                owner: i as u8,
                input,
                base: signal.base,
            };
        }
        if found {
            Ok(())
        } else {
            Err(Invalid::Node.into())
        }
    }
    /// Construct a complete local routing word. Preserve every other pairing.
    pub(crate) fn routing(&self, dtm: Dtm, lanes: &[Lane; 4], exclude: u8) -> u64 {
        let mut value = 0;
        for (i, l) in lanes.iter().enumerate() {
            if l.owner == UNUSED || l.owner == exclude {
                continue;
            }
            let idx = self.slots[l.owner as usize].global[dtm.domain as usize];
            value |= wire::pairing(i as u8, l.input, idx).unwrap_or(0);
        }
        if value != 0 {
            value |= 1;
        }
        value
    }
    /// Active filters are compatible by construction, one field per bank.
    pub(crate) fn selectors(&self, base: u32, lanes: &[Lane; 4], exclude: u8) -> (u32, u32) {
        let mut value = 0;
        let mut high = 0;
        for (i, l) in lanes.iter().enumerate() {
            if l.owner == UNUSED || l.owner == exclude || l.base != base {
                continue;
            }
            if let Event::Node { selector, .. } = self.slots[l.owner as usize].event {
                value |= u32::from(selector.event) << (8 * i);
                high |= u32::from(selector.occupancy);
            }
        }
        (value, high)
    }
}
