//! The Holi graphics clock block as hardware sees it: two Fabia PLLs, two
//! glitch-free generators and their gates.
//!
//! Offsets, mux inputs and voltage corners are written out here from the
//! vendor's gpucc-holi.c and the phone's device tree, not taken from the
//! driver's tables, so a wrong table disagrees with the model. Sequencing
//! mistakes that silicon answers with a glitch or a hang are collected as
//! [`Hazard`]s.
use crate::{Model, Stall};
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_cc::Rail;
use std::collections::BTreeMap;

const XO: u64 = 19_200_000;
const CMD_UPDATE: u32 = 1;
const CMD_ROOT_EN: u32 = 2;
const OFF: u32 = 1 << 31;
const MODE_OUTCTRL: u32 = 1;
const MODE_RESET_N: u32 = 1 << 2;
const MODE_UPDATE: u32 = 1 << 22;
const MODE_BYPASS: u32 = 1 << 23;
const MODE_ACK: u32 = 1 << 29;
const MODE_LOCK: u32 = 1 << 31;
const L: usize = 0x04;
const USER: usize = 0x0c;
const OPMODE: usize = 0x2c;
const FRAC: usize = 0x38;
const CFG: usize = 0x04;
/// GX_GFX3D generator.
pub const GFX3D: usize = 0;
/// GMU generator.
pub const GMU: usize = 1;
const PLLS: [usize; 2] = [0x000, 0x100];
const ROOTS: [usize; 2] = [0x101c, 0x1120];
/// The gate that hands the core clock to the GX domain.
pub const GX_GFX3D: usize = 0x1054;
/// (control word, generator, status bit implemented)
const GATES: [(usize, Option<usize>, bool); 11] = [
    (0x1078, None, false),
    (0x10a4, Some(GFX3D), false),
    (0x10a8, Some(GFX3D), false),
    (0x1098, Some(GMU), true),
    (0x108c, None, false),
    (0x1004, None, false),
    (0x109c, None, true),
    (0x1060, None, false),
    (GX_GFX3D, Some(GFX3D), false),
    (0x1064, Some(GMU), true),
    (0x1090, None, true),
];
/// kgsl,gpu-pwrlevels of the phone: (MHz, RPM corner). The same corners
/// bound the generator on MX.
const CORE: [(u64, u16); 7] = [
    (253, 0x40),
    (355, 0x80),
    (430, 0xc0),
    (565, 0x100),
    (650, 0x140),
    (800, 0x180),
    (875, 0x1a0),
];
/// Fabia VCO speed against MX.
const VCO: [(u64, u16); 4] = [(615, 0x30), (1066, 0x80), (1600, 0xc0), (2000, 0x100)];

/// A sequence that upsets real silicon.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hazard {
    /// A PLL changed frequency under a generator still selecting it.
    Relock(usize),
    /// A running PLL's multiplier was rewritten with a load still pending.
    Load(usize),
    /// A PLL stopped under a generator still selecting it.
    Stopped(usize),
    /// A generator was switched to a stopped or unsettled source.
    Unsettled(usize),
    /// A generator was reprogrammed while its last change was pending.
    Torn(usize),
    /// A rail was below what the running clocks need.
    Undervolt {
        /// Rail.
        rail: Rail,
        /// Corner in force.
        have: u16,
        /// Corner needed.
        need: u16,
    },
    /// Retention changed again within a microsecond.
    Retention(usize),
}
#[derive(Clone, Copy, Default)]
struct Pll {
    /// Loaded multiplier, in hertz.
    hz: u64,
    running: bool,
    alive: bool,
    stable: Option<Instant>,
}
#[derive(Clone, Copy)]
struct Generator {
    /// Configuration after the last completed update.
    live: u32,
    on: bool,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Unit {
    Pll(usize),
    Root(usize),
    Gate(usize),
}
/// Hardware state behind the registers.
pub(crate) struct Gpu {
    plls: [Pll; 2],
    roots: [Generator; 2],
    queue: Vec<(Instant, Unit)>,
    stalled: bool,
    rails: Option<[u16; 3]>,
    pub hazards: Vec<Hazard>,
    pub latency: Duration,
    pub absent: BTreeMap<usize, u32>,
    retain: BTreeMap<usize, Instant>,
    /// Every distinct core frequency delivered to GX.
    pub delivered: Vec<u64>,
}
impl Gpu {
    fn note(&mut self, h: Hazard) {
        if self.hazards.last() != Some(&h) {
            self.hazards.push(h);
        }
    }
}
/// The PLL or fixed rate behind one mux input.
fn input(root: usize, cfg: u32) -> Result<usize, u64> {
    match (root, cfg >> 8 & 7) {
        (_, 0) => Err(XO),
        (GFX3D, 1 | 2) | (GMU, 1) => Ok(0),
        (GFX3D, 3 | 4) | (GMU, 3) => Ok(1),
        (_, 5) => Err(600_000_000),
        (GMU, 6) => Err(300_000_000),
        _ => Err(0),
    }
}
fn corner(table: &[(u64, u16)], hz: u64) -> u16 {
    table
        .iter()
        .find(|e| hz <= e.0 * 1_000_000 + 1_000)
        .map_or(u16::MAX, |e| e.1)
}
impl Model {
    pub(crate) fn gpu_reset(&mut self) {
        for o in ROOTS {
            self.poke(o, OFF);
            self.poke(o + CFG, 1);
        }
        for (o, _, _) in GATES {
            // Gates without a usable status bit read as halted for good.
            self.poke(o, OFF);
        }
        self.gpu = Some(Gpu {
            plls: [Pll::default(); 2],
            roots: [Generator { live: 1, on: false }; 2],
            queue: Vec::new(),
            stalled: false,
            rails: None,
            hazards: Vec::new(),
            latency: Duration::ZERO,
            absent: BTreeMap::new(),
            retain: BTreeMap::new(),
            delivered: Vec::new(),
        });
    }
    fn gpu(&self) -> &Gpu {
        self.gpu.as_ref().expect("the graphics block")
    }
    fn gpu_mut(&mut self) -> &mut Gpu {
        self.gpu.as_mut().expect("the graphics block")
    }
    /// Sequencing mistakes so far. Graphics block only.
    #[must_use]
    pub fn hazards(&self) -> &[Hazard] {
        &self.gpu().hazards
    }
    /// Delay every status change after its control write.
    pub fn latency(&mut self, d: Duration) {
        self.gpu_mut().latency = d;
    }
    /// Register bits this part does not implement. They read zero.
    pub fn absent(&mut self, offset: usize, bits: u32) {
        self.gpu_mut().absent.insert(offset, bits);
    }
    /// Move a rail. The first call starts checking levels.
    pub fn supply(&mut self, rail: Rail, level: u16) {
        self.gpu_mut().rails.get_or_insert([0; 3])[rail as usize] = level;
        self.gpu_levels();
    }
    /// Level of one rail, zero until it is first supplied.
    #[must_use]
    pub fn supplied(&self, rail: Rail) -> u16 {
        self.gpu().rails.map_or(0, |r| r[rail as usize])
    }
    /// Frequency leaving a generator, or zero while it is stopped.
    #[must_use]
    pub fn output_hz(&self, root: usize) -> u64 {
        let g = self.gpu().roots[root];
        if !g.on || !self.gpu_fed(root, g.live) {
            return 0;
        }
        let hz = input(root, g.live).map_or_else(|hz| hz, |p| self.gpu().plls[p].hz);
        let half = u64::from(g.live & 31).max(1) + 1;
        hz * 2 / half
    }
    /// Core clock crossing into the GX domain, or zero.
    #[must_use]
    pub fn core_hz(&self) -> u64 {
        if self.word(GX_GFX3D) & 1 == 0 {
            0
        } else {
            self.output_hz(GFX3D)
        }
    }
    /// Distinct core frequencies delivered so far.
    #[must_use]
    pub fn delivered(&self) -> &[u64] {
        &self.gpu().delivered
    }
    // Is the source behind this configuration toggling?
    fn gpu_fed(&self, root: usize, cfg: u32) -> bool {
        match input(root, cfg) {
            Err(hz) => hz != 0,
            Ok(p) => {
                // The core uses the even and odd taps, the GMU the main one.
                let tap = match (root, cfg >> 8 & 7) {
                    (GFX3D, 1 | 3) => 2,
                    (GFX3D, _) => 4,
                    _ => 1,
                };
                self.gpu().plls[p].alive && self.word(PLLS[p] + USER) & tap != 0
            }
        }
    }
    fn gpu_selected(&self, p: usize) -> bool {
        (0..2).any(|r| input(r, self.gpu().roots[r].live) == Ok(p))
    }
    /// Filter and store a write, then let the units it reaches react.
    pub(crate) fn gpu_write(&mut self, now: Instant, o: usize, value: u32) {
        let old = self.word(o);
        let g = self.gpu();
        let gate = GATES.iter().position(|g| g.0 == o);
        let status = if ROOTS.contains(&o) || gate.is_some() {
            OFF
        } else if PLLS.contains(&o) {
            MODE_ACK | MODE_LOCK
        } else {
            0
        };
        let absent = g.absent.get(&o).copied().unwrap_or(0);
        self.poke(o, (value & !status | old & status) & !absent);
        let value = self.word(o);
        for (i, base) in PLLS.into_iter().enumerate() {
            if !(base..base + 0x40).contains(&o) {
                continue;
            }
            let mode = self.word(base);
            if (o == base + L || o == base + FRAC)
                && old != value
                && mode & (MODE_UPDATE | MODE_ACK) != 0
                && self.gpu().plls[i].running
            {
                self.gpu_mut().note(Hazard::Load(i));
            }
            // Stopping takes effect at once.
            let run = self.gpu_wants(i);
            let alive = run && mode & MODE_OUTCTRL != 0 && self.gpu().plls[i].running;
            let was = self.gpu().plls[i];
            if was.alive && !alive && self.gpu_selected(i) {
                self.gpu_mut().note(Hazard::Stopped(i));
            }
            let g = &mut self.gpu_mut().plls[i];
            g.alive = alive;
            if !run {
                g.running = false;
                self.poke(base, self.word(base) & !MODE_LOCK);
            }
            self.gpu_post(now, Unit::Pll(i));
        }
        for (i, base) in ROOTS.into_iter().enumerate() {
            if o == base + CFG && old != value && self.word(base) & CMD_UPDATE != 0 {
                self.gpu_mut().note(Hazard::Torn(i));
            }
            if o == base {
                self.gpu_post(now, Unit::Root(i));
            }
        }
        if let Some(i) = gate {
            if (old ^ value) & (3 << 13) != 0 {
                let early = self
                    .gpu_mut()
                    .retain
                    .insert(o, now)
                    .is_some_and(|t| now.since(t) < us(1));
                if early {
                    self.gpu_mut().note(Hazard::Retention(o));
                }
            }
            if let Some(r) = GATES[i].1 {
                self.gpu_post(now, Unit::Root(r));
            }
            self.gpu_post(now, Unit::Gate(i));
        }
        self.gpu_levels();
    }
    fn gpu_wants(&self, p: usize) -> bool {
        let base = PLLS[p];
        self.word(base) & MODE_RESET_N != 0 && self.word(base + OPMODE) & 1 != 0
    }
    fn gpu_post(&mut self, now: Instant, u: Unit) {
        let delay = self.gpu().latency;
        if delay.is_zero() {
            self.gpu_react(now, u);
        } else {
            self.gpu_mut().queue.push((now.saturating_add(delay), u));
        }
    }
    /// Apply due status changes and return the next.
    pub(crate) fn gpu_tick(&mut self, now: Instant) -> Option<Instant> {
        self.gpu.as_ref()?;
        // A released stall lets blocked signals catch up.
        if self.stall.is_some() {
            self.gpu_mut().stalled = true;
        } else if core::mem::take(&mut self.gpu_mut().stalled) {
            for i in 0..2 {
                self.gpu_pll(now, i);
                self.gpu_root(now, i);
            }
        }
        // Delays are equal, so the queue is ordered.
        while let Some(&(at, u)) = self.gpu().queue.first() {
            if at > now {
                return Some(at);
            }
            self.gpu_mut().queue.remove(0);
            self.gpu_react(at, u);
            self.gpu_levels();
        }
        None
    }
    fn gpu_react(&mut self, now: Instant, u: Unit) {
        match u {
            Unit::Pll(i) => self.gpu_pll(now, i),
            Unit::Root(i) => self.gpu_root(now, i),
            Unit::Gate(i) => self.gpu_gate(i),
        }
    }
    fn gpu_gate(&mut self, i: usize) {
        let (o, root, visible) = GATES[i];
        let on = self.word(o) & 1 != 0 && root.is_none_or(|r| self.gpu().roots[r].on);
        if visible && self.stall != Some(Stall::Branch) {
            self.flag(o, OFF, !on);
        }
    }
    fn gpu_pll(&mut self, now: Instant, i: usize) {
        let base = PLLS[i];
        let factor = u64::from(self.word(base + L)) << 16 | u64::from(self.word(base + FRAC));
        let hz = (XO * factor) >> 16;
        if self.gpu_wants(i) && !self.gpu().plls[i].running && self.stall != Some(Stall::Lock) {
            // Leaving standby loads the multiplier without a request.
            let p = &mut self.gpu_mut().plls[i];
            p.running = true;
            p.hz = hz;
            p.stable = Some(now);
            self.flag(base, MODE_LOCK, true);
        }
        let mode = self.word(base);
        if mode & (MODE_UPDATE | MODE_ACK) == MODE_UPDATE && self.stall != Some(Stall::Latch) {
            let p = self.gpu().plls[i];
            if p.running && p.hz != hz && self.gpu_selected(i) {
                self.gpu_mut().note(Hazard::Relock(i));
            }
            let p = &mut self.gpu_mut().plls[i];
            p.hz = hz;
            p.stable = Some(now.saturating_add(us(10)));
            if mode & MODE_BYPASS != 0 {
                self.flag(base, MODE_ACK, true);
            } else {
                self.flag(base, MODE_UPDATE, false);
            }
        }
        if mode & MODE_UPDATE == 0 && self.stall != Some(Stall::Release) {
            self.flag(base, MODE_ACK, false);
        }
        let mode = self.word(base);
        let alive = self.gpu().plls[i].running && mode & MODE_OUTCTRL != 0;
        self.gpu_mut().plls[i].alive = alive;
        for r in 0..2 {
            if input(r, self.gpu().roots[r].live) == Ok(i) {
                self.gpu_root(now, r);
            }
        }
    }
    fn gpu_root(&mut self, now: Instant, i: usize) {
        let base = ROOTS[i];
        let cmd = self.word(base);
        let wanted = cmd & CMD_ROOT_EN != 0
            || GATES
                .iter()
                .any(|g| g.1 == Some(i) && self.word(g.0) & 1 != 0);
        let live = self.gpu().roots[i].live;
        let mut on = wanted && self.gpu_fed(i, live) && self.stall != Some(Stall::Root);
        // Switching needs edges from the old source as well as the new, so
        // a generator asked to run on a dead source never completes.
        if cmd & CMD_UPDATE != 0 && (on || !wanted) && self.stall != Some(Stall::Update) {
            let next = self.word(base + CFG);
            if let Ok(p) = input(i, next) {
                let pll = self.gpu().plls[p];
                if !self.gpu_fed(i, next) || pll.stable.is_none_or(|t| now < t) {
                    self.gpu_mut().note(Hazard::Unsettled(i));
                }
            }
            self.gpu_mut().roots[i].live = next;
            self.flag(base, CMD_UPDATE, false);
            on = wanted && self.gpu_fed(i, next);
        }
        self.gpu_mut().roots[i].on = on;
        self.flag(base, OFF, !on);
        for (g, gate) in GATES.iter().enumerate() {
            if gate.1 == Some(i) {
                self.gpu_gate(g);
            }
        }
    }
    fn gpu_levels(&mut self) {
        let core = self.core_hz();
        if core != 0 && self.gpu().delivered.last() != Some(&core) {
            self.gpu_mut().delivered.push(core);
        }
        let Some(have) = self.gpu().rails else { return };
        let mut need = [0; 3];
        for p in self.gpu().plls {
            if p.running {
                need[Rail::Mx as usize] = corner(&VCO, p.hz).max(need[Rail::Mx as usize]);
            }
        }
        let gfx = self.output_hz(GFX3D);
        // Only table rates are bounded. The crystal runs at any level.
        if gfx > XO {
            need[Rail::Mx as usize] = corner(&CORE, gfx).max(need[Rail::Mx as usize]);
        }
        if core > XO {
            need[Rail::Gx as usize] = corner(&CORE, core);
        }
        if self.output_hz(GMU) > XO {
            need[Rail::Cx as usize] = 0x40;
        }
        for rail in [Rail::Cx, Rail::Mx, Rail::Gx] {
            let (have, need) = (have[rail as usize], need[rail as usize]);
            if have < need {
                self.gpu_mut().note(Hazard::Undervolt { rail, have, need });
            }
        }
    }
}
