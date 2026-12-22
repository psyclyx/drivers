//! The two graphics power domains behind one register window.
//!
//! CX feeds the bus side and other masters can hold it. GX feeds the core,
//! whose memories have to be reset and reconnected each time power
//! returns. Offsets are written out here from the phone's device tree, not
//! taken from the driver. A transition in the wrong order still happens,
//! as on silicon, and is remembered as a [`Violation`].
use core::time::Duration;
use hw::{
    Instant,
    time::{ns, us},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Bytes in the clock controller's window.
pub const WINDOW: usize = 0x9000;
const CX: usize = 0x106c;
const CX_STATUS: usize = 0x1540;
const GX: usize = 0x100c;
const SW_RESET: usize = 0x1008;
const ACD_RESET: usize = 0x1160;
const ACD_MISC: usize = 0x8004;
const DOMAIN: usize = 0x1508;
const ON: u32 = 1 << 31;
const COLLAPSE: u32 = 1;
const CLAMP: u32 = 1;
const MEM_RESET: u32 = 1 << 4;
const OFFSETS: [usize; 7] = [CX, CX_STATUS, GX, SW_RESET, ACD_RESET, ACD_MISC, DOMAIN];
/// Lowest parent corner at which the core switch may move, RPM retention.
pub const PARENT_MIN: u16 = 0x10;

/// Initial state and response times.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Firmware left both domains on and connected.
    pub on: bool,
    /// Vote change to power change.
    pub latency: Duration,
    /// Further delay of CX's status word when rising, and of its control
    /// word's power bit when falling.
    pub lag: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            on: false,
            latency: us(4),
            lag: us(3),
        }
    }
}
/// Which switch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Domain {
    /// Bus side.
    Cx,
    /// Core.
    Gx,
}
/// A transition silicon does not promise to survive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Violation {
    /// GX powered up without a 100 us block reset since it last lost power.
    NoReset(usize),
    /// GX powered up without a 1 us memory reset since it last lost power.
    NoMemoryReset,
    /// GX powered up with this reset or isolation still asserted.
    Held(usize),
    /// A core reset or isolation asserted while GX was running.
    Live(usize),
    /// GX collapsed without its ACD reset held.
    NoAcdHold,
    /// GX switched without CX.
    NoCx,
    /// CX collapsed with GX up or not isolated.
    GxLeftBehind,
    /// CX switched back on within 100 us.
    Rushed,
    /// The GX parent supply was too low for a transition.
    Parent(u16),
    /// A vote changed while the parent clock still ran.
    ClockRunning,
}
/// Persistent misbehaviour, per domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The switch does not move.
    Stuck(Domain),
    /// The control word ignores writes.
    Locked(Domain),
}
#[derive(Default)]
struct Switch {
    powered: bool,
    move_at: Option<(Instant, bool)>,
    changed: Option<Instant>,
    voted_off: Option<Instant>,
}
/// Both domains.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    words: BTreeMap<usize, u32>,
    switches: [Switch; 2],
    /// Delayed copy of CX's power for its status and control words.
    late: Option<Instant>,
    asserted: BTreeMap<usize, Instant>,
    done: [bool; 3],
    memory: (Option<Instant>, bool),
    /// Bits this part does not implement, by offset. They read zero.
    pub absent: BTreeMap<usize, u32>,
    /// Another master holds CX.
    pub other_vote: bool,
    /// GX parent corner, unchecked while `None`.
    pub parent: Option<u16>,
    /// The core clock runs. Set by whoever models the clock controller.
    pub core_clock: bool,
    fault: Option<Fault>,
    /// Mistakes so far.
    pub violations: Vec<Violation>,
    /// Ordered writes.
    pub writes: Vec<(usize, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start from firmware's state.
    pub fn new(cfg: ModelConfig) -> Self {
        let vote = if cfg.on { 0 } else { COLLAPSE };
        let switch = || Switch {
            powered: cfg.on,
            ..Switch::default()
        };
        Self {
            presence: Presence::new(WINDOW),
            cfg,
            // Firmware's own wait counts, and an unrelated bit to preserve.
            words: BTreeMap::from([(CX, vote | 0x2080), (GX, vote | 0x2080)]),
            switches: [switch(), switch()],
            late: None,
            asserted: BTreeMap::new(),
            done: [false; 3],
            memory: (None, false),
            absent: BTreeMap::new(),
            other_vote: false,
            parent: None,
            core_clock: false,
            fault: None,
            violations: Vec::new(),
            writes: Vec::new(),
        }
    }
    /// Initial configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Is this one of the power controller's own registers? The rest of
    /// the window belongs to the clock controller.
    #[must_use]
    pub fn claims(offset: usize) -> bool {
        OFFSETS.contains(&(offset & !3))
    }
    /// Set or clear a fault. A stuck switch starts moving when cleared.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Physical power.
    #[must_use]
    pub const fn powered(&self, d: Domain) -> bool {
        self.switches[d as usize].powered
    }
    /// May a master touch registers inside the domain? Memories come up in
    /// stages, so not before two microseconds have passed.
    #[must_use]
    pub fn usable(&self, d: Domain, now: Instant) -> bool {
        let s = &self.switches[d as usize];
        let settled = s
            .changed
            .is_none_or(|t| now.since(t) >= us(2).saturating_sub(ns(1)));
        let open = d == Domain::Cx
            || [SW_RESET, ACD_RESET, ACD_MISC]
                .iter()
                .all(|&o| self.word(o) & 1 == 0)
                && self.word(DOMAIN) & (CLAMP | MEM_RESET) == 0
                && self.usable(Domain::Cx, now);
        s.powered && settled && open
    }
    /// Raw word.
    #[must_use]
    pub fn word(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    fn note(&mut self, v: Violation) {
        self.violations.push(v);
    }
    /// Report the core clock, flagging a stop that comes too late.
    pub fn clocked(&mut self, on: bool) {
        self.core_clock = on;
    }
    fn wants(&self, d: Domain) -> bool {
        let word = self.word([CX, GX][d as usize]);
        word & COLLAPSE == 0 || d == Domain::Cx && self.other_vote
    }
    fn vote(&mut self, now: Instant, d: Domain) {
        let on = self.wants(d);
        let s = &mut self.switches[d as usize];
        if s.move_at.map_or(s.powered, |m| m.1) == on {
            return;
        }
        s.move_at = (s.powered != on).then(|| (now.saturating_add(self.cfg.latency), on));
        let cx_up = self.switches[Domain::Cx as usize].powered;
        if d == Domain::Cx {
            if !on {
                self.switches[0].voted_off = Some(now);
                let isolated = self.word(DOMAIN) & CLAMP != 0;
                if self.switches[1].powered || self.wants(Domain::Gx) || !isolated {
                    self.note(Violation::GxLeftBehind);
                }
            } else if self.switches[0]
                .voted_off
                .is_some_and(|t| now.since(t) < us(100))
            {
                self.note(Violation::Rushed);
            }
            return;
        }
        if !cx_up {
            self.note(Violation::NoCx);
        }
        if self.core_clock {
            self.note(Violation::ClockRunning);
        }
        if let Some(level) = self.parent
            && level < PARENT_MIN
        {
            self.note(Violation::Parent(level));
        }
        if on {
            for (i, o) in [SW_RESET, ACD_RESET, ACD_MISC].into_iter().enumerate() {
                if !self.done[i] {
                    self.note(Violation::NoReset(o));
                }
                if self.word(o) & 1 != 0 {
                    self.note(Violation::Held(o));
                }
            }
            if !self.memory.1 {
                self.note(Violation::NoMemoryReset);
            }
            if self.word(DOMAIN) & (CLAMP | MEM_RESET) != 0 {
                self.note(Violation::Held(DOMAIN));
            }
        } else if self.word(ACD_MISC) & 1 == 0 {
            self.note(Violation::NoAcdHold);
        }
    }
    fn companion(&mut self, now: Instant, o: usize, old: u32, new: u32) {
        // Once the vote is in, the core is on its way up.
        let live = self.powered(Domain::Gx) && self.wants(Domain::Gx) || {
            self.switches[1].move_at.is_some_and(|m| m.1)
        };
        let bits = if o == DOMAIN { CLAMP | MEM_RESET } else { 1 };
        // The ACD reset opens a collapse, so it lands on a running core.
        if live && new & !old & bits != 0 && o != ACD_MISC {
            self.note(Violation::Live(o));
        }
        if o == DOMAIN {
            if new & !old & MEM_RESET != 0 {
                self.memory.0 = Some(now);
            }
            if old & !new & MEM_RESET != 0 {
                let start = self.memory.0.take();
                self.memory.1 |= start.is_some_and(|t| now.since(t) >= us(1));
            }
            return;
        }
        let i = [SW_RESET, ACD_RESET, ACD_MISC]
            .iter()
            .position(|&r| r == o)
            .expect("a reset");
        if new & !old & 1 != 0 {
            self.asserted.insert(o, now);
            self.done[i] = false;
        }
        if old & !new & 1 != 0 {
            let start = self.asserted.remove(&o);
            self.done[i] = start.is_some_and(|t| now.since(t) >= us(100));
        }
    }
    fn step(&mut self, now: Instant) -> Option<Instant> {
        let mut next = None;
        let mut soon = |t: Instant| next = Some(next.map_or(t, |n: Instant| n.min(t)));
        for d in [Domain::Cx, Domain::Gx] {
            let Some((at, on)) = self.switches[d as usize].move_at else {
                continue;
            };
            if self.fault == Some(Fault::Stuck(d)) {
                continue;
            }
            if now < at {
                soon(at);
                continue;
            }
            let s = &mut self.switches[d as usize];
            s.move_at = None;
            s.powered = on;
            s.changed = Some(at);
            if d == Domain::Cx {
                self.late = Some(at.saturating_add(self.cfg.lag));
            } else if !on {
                // Everything the sequence did is lost with the power.
                self.done = [false; 3];
                self.memory = (None, false);
            }
        }
        if let Some(at) = self.late {
            if now < at {
                soon(at);
            } else {
                self.late = None;
            }
        }
        next
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        sim::catch_up(self, cx);
        let word = self.word(o);
        let up = self.powered(Domain::Cx);
        let bit = |on| if on { ON } else { 0 };
        match o {
            // The control word's bit covers the whole time the domain is
            // even partly up, the status word's only the usable part.
            CX => word | bit(up || self.late.is_some()),
            CX_STATUS => bit(up && self.late.is_none()),
            GX => word | bit(self.powered(Domain::Gx)),
            _ => word,
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        sim::catch_up(self, cx);
        assert!(Self::claims(o), "write to {o:#x}");
        self.writes.push((o, value));
        let domain = match o {
            CX => Some(Domain::Cx),
            GX => Some(Domain::Gx),
            _ => None,
        };
        if o == CX_STATUS || domain.is_some_and(|d| self.fault == Some(Fault::Locked(d))) {
            return;
        }
        let old = self.word(o);
        let new = value & !ON & !self.absent.get(&o).copied().unwrap_or(0);
        self.words.insert(o, new);
        match domain {
            Some(d) => self.vote(cx.now(), d),
            None => self.companion(cx.now(), o, old, new),
        }
        if let Some(at) = self.step(cx.now()) {
            cx.wake_at(at);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.step(cx.now())
    }
}
