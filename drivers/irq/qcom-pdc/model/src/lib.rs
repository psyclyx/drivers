//! Both PDCs and the SPI configuration, with signal lines and the pending
//! interrupts of the GIC behind them.
//!
//! The regions lie one after the other, see [`SPI`] and [`PCIE`]. A new
//! polarity raises the interrupt if the signal then counts as active, the
//! phantom that Linux clears.
#![forbid(unsafe_code)]
use hw::{Instant, Window};
use qcom_pdc::{
    Config, Controller, Pcie, Pin,
    regs::{IRQ_CFG, IRQ_ENABLE_BANK, IRQ_GP_SELECT, PDC_VERSION, Pin as Cfg, VERSION_3_2},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, BTreeSet};

/// Offset of the SPI configuration in this model.
pub const SPI: usize = 0x1_0000;
/// Offset of the PDC of the PCIe block in this model.
pub const PCIE: usize = 0x2_0000;

/// A controller for a mapping of this model.
pub fn controller<M: hw::Mmio + Clone>(m: M) -> Controller<Window<M>> {
    Controller::new(
        Window::new(m.clone(), 0),
        Window::new(m, SPI),
        Config::SM8850,
    )
}
/// The PCIe side.
pub fn pcie<M: hw::Mmio>(m: M) -> Pcie<Window<M>> {
    Pcie::new(Window::new(m, PCIE), qcom_pdc::pcie::SM8850)
}
/// What the model can do wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Settings do not change.
    Stuck,
}
/// The device.
pub struct Model {
    presence: Presence,
    version: u32,
    mem: BTreeMap<usize, u32>,
    lines: BTreeSet<u8>,
    fault: Option<Injection>,
    /// Pending interrupts at the GIC.
    pub pending: BTreeSet<u32>,
    /// Broken rules.
    pub violations: Vec<String>,
}
impl Model {
    /// All lines low. Firmware left some pins on.
    pub fn new(version: u32) -> Self {
        let mut mem = BTreeMap::from([(PDC_VERSION.offset, version)]);
        for i in [3, 40, 179] {
            if version < VERSION_3_2 {
                *mem.entry(IRQ_ENABLE_BANK.offset + i / 32 * 4).or_insert(0) |= 1 << (i % 32);
            } else {
                mem.insert(IRQ_CFG.offset + 4 * i, 8);
            }
        }
        Self {
            presence: Presence::new(PCIE + 0x1_0000),
            version,
            mem,
            lines: BTreeSet::new(),
            fault: None,
            pending: BTreeSet::new(),
            violations: Vec::new(),
        }
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Raw register.
    pub fn register(&self, offset: usize) -> u32 {
        self.mem.get(&offset).copied().unwrap_or(0)
    }
    /// Set a raw register.
    pub fn poke(&mut self, offset: usize, v: u32) {
        self.mem.insert(offset, v);
    }
    /// A deep sleep: the pins are lost, the SPI configuration is not.
    pub fn forget(&mut self) {
        self.mem
            .retain(|o, _| *o >= SPI || *o == PDC_VERSION.offset);
        self.pending.clear();
    }
    /// Whether a pin is forwarded.
    pub fn enabled(&self, pin: u8) -> bool {
        let i = usize::from(pin);
        if self.version < VERSION_3_2 {
            self.register(IRQ_ENABLE_BANK.offset + i / 32 * 4) >> (i % 32) & 1 != 0
        } else {
            self.cfg(i).is_set(Cfg::ENABLE)
        }
    }
    /// Pins that are forwarded.
    pub fn forwarded(&self) -> Vec<u8> {
        (0..=u8::MAX).filter(|p| self.enabled(*p)).collect()
    }
    /// The input that a GPIO multiplexer of the PCIe side passes on, and
    /// the settings of its pin.
    pub fn pcie(&self, mux: usize, pin: usize) -> (u32, u32) {
        (
            self.register(PCIE + IRQ_GP_SELECT.offset + 0x14 * mux),
            self.register(PCIE + IRQ_CFG.offset + 4 * pin),
        )
    }
    fn cfg(&self, i: usize) -> Cfg {
        Cfg(self.register(IRQ_CFG.offset + 4 * i))
    }
    fn high(&self, pin: Pin) -> bool {
        self.lines.contains(&pin.index())
    }
    // The signal as the GIC sees it: low and falling are inverted.
    fn output(&self, pin: Pin) -> bool {
        let t = self.cfg(usize::from(pin.index())).get(Cfg::TYPE);
        self.high(pin) == (t & 4 != 0)
    }
    // Whether the GIC takes the interrupt as a level.
    fn level(&self, pin: Pin) -> bool {
        let spi = pin.intid() - 32;
        self.register(SPI + spi as usize / 32 * 4) >> (spi % 32) & 1 != 0
    }
    fn update(&mut self, pin: Pin, before: bool) {
        let both = self.cfg(usize::from(pin.index())).get(Cfg::TYPE) == 7;
        let after = self.output(pin);
        if self.enabled(pin.index()) && before != after && (after || both) {
            self.pending.insert(pin.intid());
        }
    }
    /// Drive a line.
    pub fn drive(&mut self, pin: Pin, high: bool) {
        let before = self.output(pin);
        if high {
            self.lines.insert(pin.index());
        } else {
            self.lines.remove(&pin.index());
        }
        self.update(pin, before);
        // A level goes away with its signal.
        if self.level(pin) && !self.output(pin) {
            self.pending.remove(&pin.intid());
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.register(o)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        let pin = o
            .checked_sub(IRQ_CFG.offset)
            .and_then(|i| u8::try_from(i / 4).ok())
            .and_then(|i| Config::SM8850.pin(i));
        if o == PDC_VERSION.offset {
            self.violations.push(format!("version written: {v:#x}"));
            return;
        }
        if self.fault == Some(Injection::Stuck) {
            return;
        }
        let before = pin.map(|p| self.output(p));
        self.mem.insert(o, v);
        if let (Some(p), Some(b)) = (pin, before) {
            if v & 8 != 0 && self.version < VERSION_3_2 {
                self.violations.push("enable bit of a later version".into());
            }
            self.update(p, b);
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
    fn tick(&mut self, _: &mut Ctx) -> Option<Instant> {
        None
    }
}
