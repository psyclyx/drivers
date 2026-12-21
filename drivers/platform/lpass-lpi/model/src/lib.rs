//! Simulated LPASS pads, shared slew words and reset behavior.
#![forbid(unsafe_code)]
use lpass_lpi::regs::{GPIO_CFG, GPIO_VALUE, PADS, SLEW_BYTES, STRIDE};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Auxiliary window offset within the combined simulation.
pub const AUX: usize = PADS * STRIDE;
/// Initial levels and slew words.
#[derive(Debug, Default, Clone, Copy)]
pub struct ModelConfig {
    /// Bit mask of external high levels, in physical slot order.
    pub inputs: u32,
    /// Reset value of each shared drive slew word.
    pub slew: u32,
}
/// Register-level fault controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Ignore writes to the selected physical slot.
    Locked(u8),
    /// Ignore all writes to the auxiliary window.
    Slew,
}
/// Two simulated MMIO windows with pad direction and pin levels.
pub struct Model {
    cfg: ModelConfig,
    fault: Option<Fault>,
    power: bool,
    presence: Presence,
    inputs: u32,
    control: [u32; PADS],
    latch: [u32; PADS],
    slew: [u32; SLEW_BYTES / 4],
    /// Driven GPIO level changes in order of occurrence.
    pub transitions: Vec<(u8, Option<bool>)>,
}
impl Model {
    /// Instantiate powered and with GPIO drivers disabled.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: None,
            power: true,
            presence: Presence::new(AUX + SLEW_BYTES),
            inputs: cfg.inputs,
            control: [0; PADS],
            latch: [0; PADS],
            slew: [cfg.slew; SLEW_BYTES / 4],
            transitions: Vec::new(),
        }
    }
    /// Initial hardware configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject or clear a write fault.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Permanently remove both windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Cycle the LPASS domain. All configuration registers reset on power loss.
    pub fn power(&mut self, on: bool) {
        self.power = on;
        if !on {
            self.control.fill(0);
            self.latch.fill(0);
            self.slew.fill(self.cfg.slew);
        }
    }
    /// Change the externally visible level.
    pub fn input(&mut self, slot: u8, high: bool) {
        assert!(usize::from(slot) < PADS);
        self.inputs = (self.inputs & !(1 << slot)) | (u32::from(high) << slot);
    }
    /// Inspect one physical configuration word.
    pub fn config_word(&self, slot: u8) -> u32 {
        self.control[usize::from(slot)]
    }
    /// Inspect one auxiliary word.
    pub fn slew_word(&self, word: usize) -> u32 {
        self.slew[word]
    }
    /// Current GPIO output or high impedance.
    pub fn output(&self, slot: u8) -> Option<bool> {
        let index = usize::from(slot);
        (self.control[index] & 0x23c == 0x200).then(|| self.latch[index] & 2 != 0)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        if offset >= AUX {
            return self.slew[(offset - AUX) / 4];
        }
        let slot = offset / STRIDE;
        let reg = offset % STRIDE;
        if reg == GPIO_CFG.offset {
            self.control[slot]
        } else if reg == GPIO_VALUE.offset {
            let high = self
                .output(slot as u8)
                .unwrap_or(self.inputs & (1 << slot) != 0);
            self.latch[slot] | u32::from(high)
        } else {
            0
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, offset: usize, value: u32) {
        if offset >= AUX {
            if self.fault != Some(Fault::Slew) {
                self.slew[(offset - AUX) / 4] = value;
            }
            return;
        }
        let slot = offset / STRIDE;
        let index = slot as u8;
        if self.fault == Some(Fault::Locked(index)) {
            return;
        }
        let before = self.output(index);
        let reg = offset % STRIDE;
        if reg == GPIO_CFG.offset {
            self.control[slot] = value;
        } else if reg == GPIO_VALUE.offset {
            self.latch[slot] = value & 2;
        }
        let after = self.output(index);
        if before != after {
            self.transitions.push((index, after));
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        if !self.power {
            return u64::MAX;
        }
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.power && self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
}
