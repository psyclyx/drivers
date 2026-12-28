//! Holi and Canoe pin levels, edge latch, level reassertion and shared SD pads.
#![forbid(unsafe_code)]
use gpio::Trigger;
use hw::Reg;
use qcom_tlmm::{
    Pin, Soc,
    regs::{GPIO_CFG, WAKE_ENABLE},
    wire::{EGPIO_PRESENT, WAKE_GATE, WAKE_PRESENT},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Initial pad assignment.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// An optional pin with hardware extended GPIO support.
    pub extended: Option<Pin>,
}
/// Changes from outside the register interface.
#[derive(Debug, Clone, Copy)]
pub enum Injection {
    /// External line transition.
    Input(Pin, bool),
    /// Latch a raw status bit independently of the input.
    Pending(Pin),
    /// Ignore the next update of this pin's wake bit.
    DropWake(Pin),
}
/// Sparse TLMM window.
pub struct TlmmModel {
    cfg: ModelConfig,
    soc: Soc,
    levels: [bool; 217],
    presence: Presence,
    words: BTreeMap<usize, u32>,
    drop_wake: Option<(usize, u32)>,
}
impl Default for TlmmModel {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl TlmmModel {
    /// Construct the register window.
    pub fn new(cfg: ModelConfig) -> Self {
        Self::build(Soc::Holi, cfg)
    }
    /// The Canoe window after reset. Each pad says by itself if it has a
    /// second owner and a wake gate.
    pub fn canoe() -> Self {
        let mut d = Self::build(Soc::Canoe, ModelConfig::default());
        for pin in (0..=u8::MAX).filter_map(|n| Pin::on(Soc::Canoe, n).ok()) {
            if pin.mux("egpio").is_ok() {
                d.extended(pin);
            }
            if pin.pdc().is_some() {
                d.words.insert(base(pin) + 8, WAKE_PRESENT);
            }
        }
        d
    }
    fn build(soc: Soc, cfg: ModelConfig) -> Self {
        let mut d = Self {
            cfg,
            soc,
            levels: [false; 217],
            presence: Presence::new(0x80_0000),
            words: BTreeMap::new(),
            drop_wake: None,
        };
        if let Some(pin) = cfg.extended {
            d.extended(pin);
        }
        d
    }
    /// Initial pad assignment.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Drive an input, latch an interrupt or suppress a wake bit update.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Input(pin, high) => self.input(pin, high),
            Injection::DropWake(pin) => {
                self.drop_wake = pin
                    .wake()
                    .map(|(i, mask)| (WAKE_ENABLE.at(i, 4).offset, mask));
            }
            Injection::Pending(pin) => *self.words.entry(base(pin) + 12).or_default() |= 1,
        }
    }

    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Register at a particular pad or group.
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.at(r.offset)
    }
    fn is_pad(&self, o: usize) -> bool {
        let end = match self.soc {
            Soc::Holi => WAKE_ENABLE.offset,
            Soc::Canoe => GPIO_CFG.at(217, 4096).offset,
        };
        (GPIO_CFG.offset..end).contains(&o)
    }
    // Enabled, and on Canoe also routed to the application processor.
    fn forwards(&self, cfg: u32) -> bool {
        cfg & 1 != 0 && (self.soc == Soc::Holi || (cfg >> 8) & 7 == 3)
    }
    /// The level that the PDC sees on a Canoe pin, if its gate is open.
    pub fn pdc_input(&self, pin: Pin) -> Option<bool> {
        let open = WAKE_PRESENT | WAKE_GATE;
        (self.at(base(pin) + 8) & open == open).then(|| self.at(base(pin) + 4) & 1 != 0)
    }
    fn at(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    /// Mark a pin extended.
    pub fn extended(&mut self, pin: Pin) {
        *self.words.entry(base(pin)).or_default() |= EGPIO_PRESENT;
    }
    /// External input transition.
    pub fn input(&mut self, pin: Pin, high: bool) {
        self.levels[usize::from(pin.number())] = high;
        self.refresh(base(pin));
    }
    fn transition(&mut self, a: usize, high: bool) {
        let io = self.at(a + 4);
        let cfg = self.at(a + 8);
        self.words.insert(a + 4, (io & !1) | u32::from(high));
        let trigger = match (cfg >> 2) & 3 {
            1 => Trigger::Rising,
            2 => Trigger::Falling,
            3 => Trigger::Both,
            _ if cfg & 2 != 0 => Trigger::High,
            _ => Trigger::Low,
        };
        if cfg & 16 != 0 && trigger.asserted(io & 1 != 0, high) {
            self.words.insert(a + 12, 1);
        }
    }
    fn refresh(&mut self, a: usize) {
        let v = self.at(a + 4);
        let index = (a - GPIO_CFG.offset) / 4096;
        let high = if self.at(a) & 0x23c == 0x200 {
            v & 2 != 0
        } else {
            self.levels.get(index).copied().unwrap_or(false)
        };
        self.transition(a, high);
    }
}
fn base(pin: Pin) -> usize {
    GPIO_CFG.at(usize::from(pin.number()), 4096).offset
}
impl DwordRegs for TlmmModel {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.at(o)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, value: u32) {
        if self.is_pad(o) {
            let v = match o & 4095 {
                0 => (value & !EGPIO_PRESENT) | (self.at(o) & EGPIO_PRESENT),
                4 => (self.at(o) & 1) | (value & 2),
                8 if self.soc == Soc::Canoe => {
                    (value & !WAKE_PRESENT) | (self.at(o) & WAKE_PRESENT)
                }
                12 => self.at(o) & value,
                _ => value,
            };
            self.words.insert(o, v);
            self.refresh(o & !4095);
        } else {
            let mut v = value;
            if let Some((reg, mask)) = self.drop_wake
                && reg == o
                && (self.at(o) ^ value) & mask != 0
            {
                self.drop_wake = None;
                v ^= mask;
            }
            self.words.insert(o, v);
        }
    }
}
impl Device for TlmmModel {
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
        self.presence.is_present()
            && (self.words.iter().any(|(&o, &v)| {
                self.is_pad(o) && o & 4095 == 12 && v & 1 != 0 && self.forwards(self.at(o - 4))
            }))
    }
}
