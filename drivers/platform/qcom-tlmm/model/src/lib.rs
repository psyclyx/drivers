//! Holi pin levels, edge latch, level reassertion and shared SD pads.
#![forbid(unsafe_code)]
use gpio::Trigger;
use hw::Reg;
use qcom_tlmm::{
    Pin,
    regs::{GPIO_CFG, WAKE_ENABLE},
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
    levels: [bool; 156],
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
        let mut d = Self {
            cfg,
            levels: [false; 156],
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
    fn at(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(0)
    }
    /// Mark a pin extended.
    pub fn extended(&mut self, pin: Pin) {
        *self.words.entry(base(pin)).or_default() |= 1 << 11;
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
        if (GPIO_CFG.offset..WAKE_ENABLE.offset).contains(&o) {
            let v = match o & 4095 {
                4 => (self.at(o) & 1) | (value & 2),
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
                o < WAKE_ENABLE.offset && o & 4095 == 12 && v & 1 != 0 && self.at(o - 4) & 1 != 0
            }))
    }
}
