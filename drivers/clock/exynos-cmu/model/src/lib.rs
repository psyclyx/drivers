//! Independent CMU windows on one simulated time base.
#![forbid(unsafe_code)]
use core::time::Duration;
use exynos_cmu::{
    Address, Bank, Cmu,
    regs::{BUSY, CLK_CON_DIV, CLK_CON_MUX, PLL_CON0_MUX},
};
use hw::{Bits, Instant, Reg, Window, time::us};
use sim::{Ctx, Device, Presence, Sim, SimMmio, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
const STRIDE: usize = 0x4000;
/// Layout and update timing.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Window at offset zero, for single-bank tracing.
    pub primary: Cmu,
    /// Hardware busy interval for each mux or divider.
    pub latency: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            primary: Cmu::Top,
            latency: us(2),
        }
    }
}
impl ModelConfig {
    /// Simulated window address. There is no physical memory layout dependency.
    pub const fn base(self, unit: Cmu) -> usize {
        if self.primary as u8 == unit as u8 {
            0
        } else {
            (unit as usize + 1) * STRIDE
        }
    }
}
/// Inject one persistent clock control fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore a write.
    Ignore(Address),
    /// Keep BUSY set.
    Stall(Address),
}
/// Sparse simulated CMU register banks.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    words: BTreeMap<usize, u32>,
    deadlines: BTreeMap<usize, Instant>,
    fault: Option<Injection>,
    /// Ordered control writes with the synthesized bank offsets.
    pub writes: Vec<(usize, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Empty firmware state. Disabled PLLs bypass to the oscillator.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(STRIDE * (Cmu::ALL.len() + 1)),
            words: BTreeMap::new(),
            deadlines: BTreeMap::new(),
            fault: None,
            writes: Vec::new(),
        }
    }
    /// Construction parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove all banks.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Set a fault.
    pub const fn inject(&mut self, f: Injection) {
        self.fault = Some(f);
    }
    /// Allow pending clock changes to complete.
    pub const fn release(&mut self) {
        self.fault = None;
    }
    /// Set firmware clock state before handing the bank over.
    pub fn set(&mut self, unit: Cmu, reg: Reg<u32>, word: u32) {
        assert!(reg.offset < unit.bytes() && reg.offset.is_multiple_of(4));
        let offset = self.cfg.base(unit) + reg.offset;
        self.deadlines.remove(&offset);
        self.words.insert(offset, word);
    }
    /// Inspect a raw register after a driver access.
    pub fn word(&self, unit: Cmu, r: Reg<u32>) -> u32 {
        self.peek(self.cfg.base(unit) + r.offset)
    }
    fn peek(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    fn index(&self, a: Address) -> usize {
        self.cfg.base(a.unit) + a.reg.offset
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        let mut word = self.peek(o);
        if self.deadlines.get(&o).is_some_and(|&t| cx.now() >= t)
            && !matches!(self.fault,Some(Injection::Stall(a)) if self.index(a)==o)
        {
            self.deadlines.remove(&o);
            word = word.without(BUSY);
            self.words.insert(o, word);
        }
        word
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, mut v: u32) {
        self.writes.push((o, v));
        if matches!(self.fault,Some(Injection::Ignore(a)) if self.index(a)==o) {
            return;
        }
        let local = o % STRIDE;
        if (PLL_CON0_MUX.offset..0x700).contains(&local)
            || (CLK_CON_MUX.offset..0x1200).contains(&local)
            || (CLK_CON_DIV.offset..0x1a00).contains(&local)
        {
            assert!(
                !self.read_dword(cx, o).is_set(BUSY),
                "clock written while busy"
            );
            self.deadlines.insert(o, cx.now() + self.cfg.latency);
            v = v.with(BUSY, 1);
        }
        self.words.insert(o, v);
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
}
/// Lend several views into one model.
pub fn banks<const N: usize>(s: &Sim<Model>, units: [Cmu; N]) -> [Bank<Window<SimMmio<Model>>>; N] {
    let cfg = s.with_device(|d, _| d.config());
    units.map(|u| Bank::new(u, Window::new(s.mmio(), cfg.base(u)), u.bytes()).unwrap())
}
