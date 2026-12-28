//! The power switches of one canoe clock controller behind its window.
//!
//! Bits are written out here from the vendor kernel instead of taken from
//! the driver. A transition in the wrong order still happens, as on
//! silicon, and is remembered as a [`Violation`].
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_gdsc::canoe::Domain;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

const COLLAPSE: u32 = 1;
const HARDWARE: u32 = 1 << 1;
const RETAIN: u32 = 1 << 11;
const WAITS: u32 = 0xfff << 12;
const ON: u32 = 1 << 31;
const UP: u32 = 1 << 16;
const DOWN: u32 = 1 << 15;
/// Quiet time after withdrawing a shared vote.
const REST: Duration = us(500);
/// Something the hardware does not promise to survive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Violation {
    /// A domain moved while its parent was down.
    Orphan(usize),
    /// A shared vote came back too soon after it was withdrawn.
    Hasty(usize),
    /// Powered up without its wait counts.
    Waits(usize),
    /// Powered down although its flip-flops were to be retained later.
    Dropped(usize),
}
/// Response time and what firmware left behind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Every domain starts powered, by this processor's vote.
    pub on: bool,
    /// Vote change to power change.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            on: false,
            latency: us(4),
        }
    }
}
/// Something that goes wrong until cleared.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// No switch moves.
    Stuck,
    /// Writes are lost.
    Locked,
}
#[derive(Clone, Copy)]
struct Switch {
    base: usize,
    vote: Option<(usize, u32)>,
    status: Option<usize>,
    flags: bool,
    parent: Option<usize>,
    waits: u32,
    on: bool,
    /// Another master, or the management unit, wants it on.
    other: bool,
    /// Nothing to do, so a hardware trigger lets it collapse.
    idle: bool,
    due: Option<(Instant, bool)>,
    withdrawn: Option<Instant>,
}
/// The switches of one controller.
pub struct Bank {
    presence: Presence,
    cfg: ModelConfig,
    words: BTreeMap<usize, u32>,
    switches: Vec<Switch>,
    fault: Option<Fault>,
    /// Rules broken so far.
    pub violations: Vec<Violation>,
    /// Ordered raw writes.
    pub writes: Vec<(usize, u32)>,
}
impl Bank {
    /// Every switch of one list.
    pub fn new(domains: &[Domain], cfg: ModelConfig) -> Self {
        let mut bank = Self {
            presence: Presence::new(0xa_0000),
            cfg,
            words: BTreeMap::new(),
            switches: Vec::new(),
            fault: None,
            violations: Vec::new(),
            writes: Vec::new(),
        };
        for d in domains {
            let layout = d.config.layout;
            let vote = layout.vote.map(|v| (v.offset, v.mask));
            let cycles = u32::from(d.config.clock_wait.unwrap());
            let s = Switch {
                base: layout.gdscr,
                vote,
                status: layout.status,
                flags: layout.complete,
                parent: d.parent.map(usize::from),
                waits: 2 << 20 | 2 << 16 | cycles << 12,
                on: cfg.on,
                other: false,
                idle: false,
                due: None,
                withdrawn: None,
            };
            let off = u32::from(!cfg.on);
            // Reset wait counts, and a collapse bit even where a separate
            // word holds the vote.
            bank.set(s.base, COLLAPSE, 0x0082_2000 | off);
            if let Some((o, mask)) = vote {
                bank.set(o, mask, if cfg.on { 0 } else { mask });
            }
            bank.switches.push(s);
            bank.show(bank.switches.len() - 1);
        }
        bank
    }
    /// Initial state and latency.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Start or end a fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Is a domain physically up?
    pub fn powered(&self, i: usize) -> bool {
        self.switches[i].on
    }
    /// Another master votes, or the management unit takes the switch.
    pub fn hold(&mut self, i: usize, on: bool) {
        self.switches[i].other = on;
        self.switches[i].on = on;
        self.show(i);
    }
    /// Management firmware switches a domain on through the same control
    /// word and then goes away.
    pub fn firmware(&mut self, i: usize) {
        let s = &mut self.switches[i];
        s.on = true;
        let base = s.base;
        self.set(base, COLLAPSE, RETAIN);
        self.show(i);
    }
    /// The logic in a domain has work or does not.
    pub fn idle(&mut self, i: usize, idle: bool) {
        self.switches[i].idle = idle;
    }
    /// Look at a register without an access.
    pub fn word(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    fn set(&mut self, o: usize, mask: u32, bits: u32) {
        let old = self.word(o);
        self.words.insert(o, old & !mask | bits);
    }
    fn show(&mut self, i: usize) {
        let s = self.switches[i];
        self.set(s.base, ON, if s.on { ON } else { 0 });
        if let Some(o) = s.status {
            self.set(o, ON, if s.on { ON } else { 0 });
        }
        if s.flags {
            let done = match (s.due, s.on) {
                (Some(_), _) => 0,
                (None, true) => UP,
                (None, false) => DOWN,
            };
            self.set(s.base + 4, UP | DOWN, done);
        }
    }
    fn wants(&self, s: Switch) -> bool {
        let word = self.word(s.base);
        let vote = match s.vote {
            Some((o, mask)) => self.word(o) & mask == 0,
            None => word & COLLAPSE == 0,
        };
        s.other || vote && (word & HARDWARE == 0 || !s.idle)
    }
    fn settle(&mut self, now: Instant) {
        for i in 0..self.switches.len() {
            let mut s = self.switches[i];
            if let Some((due, on)) = s.due
                && due <= now
            {
                s.due = None;
                s.on = on;
                if s.parent.is_some_and(|p| !self.switches[p].on) {
                    self.violations.push(Violation::Orphan(i));
                }
                let word = self.word(s.base);
                if on && word & WAITS != s.waits {
                    self.violations.push(Violation::Waits(i));
                }
                if !on && word & RETAIN == 0 {
                    self.violations.push(Violation::Dropped(i));
                }
                if !on && self.switches.iter().any(|c| c.parent == Some(i) && c.on) {
                    self.violations.push(Violation::Orphan(i));
                }
                self.switches[i] = s;
                self.show(i);
            }
        }
    }
    fn react(&mut self, cx: &mut Ctx) {
        for i in 0..self.switches.len() {
            let mut s = self.switches[i];
            let want = self.wants(s);
            let heading = s.due.map_or(s.on, |d| d.1);
            if want == heading {
                continue;
            }
            if self.fault == Some(Fault::Stuck) {
                continue;
            }
            s.due = (want != s.on).then(|| {
                let at = cx.now().saturating_add(self.cfg.latency);
                cx.wake_at(at);
                (at, want)
            });
            self.switches[i] = s;
            self.show(i);
        }
    }
}
impl DwordRegs for Bank {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.settle(cx.now());
        self.word(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        let now = cx.now();
        self.settle(now);
        self.writes.push((o, value));
        if self.fault == Some(Fault::Locked) {
            return;
        }
        let old = self.word(o);
        for i in 0..self.switches.len() {
            let s = &mut self.switches[i];
            let shared = s.vote.is_some() || s.status.is_some();
            let (at, mask) = s.vote.unwrap_or((s.base, COLLAPSE));
            if shared && at == o && (old ^ value) & mask != 0 {
                if value & mask != 0 {
                    s.withdrawn = Some(now);
                } else if s.withdrawn.is_some_and(|t| now.since(t) < REST) {
                    self.violations.push(Violation::Hasty(i));
                }
            }
        }
        let status = self.switches.iter().any(|s| s.base == o);
        let kept = if status { ON } else { 0 };
        self.words.insert(o, old & kept | value & !kept);
        self.react(cx);
    }
}
impl Device for Bank {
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
        self.settle(cx.now());
        self.switches.iter().filter_map(|s| Some(s.due?.0)).min()
    }
}
