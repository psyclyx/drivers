//! I²C target with the NU1669 command buffer, flags and program memory.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{Instant, time::ms};
use i2c_model::Target;
use nu1669::{
    Sample,
    wire::{info, reg},
};
use sim::Presence;

/// Power-on contents.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Firmware version, or `None` for empty program memory.
    pub version: Option<u8>,
    /// Time the firmware takes to accept a buffered write.
    pub accept: Duration,
    /// Time for one memory word.
    pub word: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: Some(0x21),
            accept: ms(1),
            word: hw::time::us(150),
        }
    }
}
/// Injected condition. Stays until replaced.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The firmware never accepts a buffered write.
    Buffer,
    /// The direct path does not close.
    Refuse,
    /// The direct path does not open.
    Weld,
    /// Program memory stays locked.
    Locked,
    /// A memory word never completes.
    Word,
    /// One stored word is damaged.
    Damage,
}
/// Device state.
pub struct Model {
    cfg: ModelConfig,
    regs: Vec<u8>,
    memory: Vec<u8>,
    index: u16,
    address: u8,
    now: Instant,
    accept: Option<Instant>,
    word: Option<Instant>,
    unlock: usize,
    sealed: bool,
    fault: Option<Fault>,
    presence: Presence,
    log: Vec<(u8, Vec<u8>)>,
    violations: u32,
}
const TEST_MODE: [u8; 5] = [0x00, 0x2d, 0xd2, 0x22, 0xdd];
impl Model {
    /// Powered device.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            regs: vec![0; 0x1_0000],
            memory: Vec::new(),
            index: 0,
            address: 0,
            now: Instant::ZERO,
            accept: None,
            word: None,
            unlock: 0,
            sealed: false,
            fault: None,
            presence: Presence::new(0),
            log: Vec::new(),
            violations: 0,
        };
        if cfg.version.is_some() {
            m.identify();
        }
        m
    }
    fn identify(&mut self) {
        for (at, v) in [0x69, 0x16, 0, 4].into_iter().enumerate() {
            self.regs[usize::from(reg::INFO) + at] = v;
        }
    }
    /// Byte in the shared structure.
    #[must_use]
    pub fn info(&self, at: u8) -> u8 {
        self.regs[usize::from(reg::INFO) + usize::from(at)]
    }
    /// Set bytes in the shared structure.
    pub fn set_info(&mut self, at: u8, data: &[u8]) {
        let at = usize::from(reg::INFO) + usize::from(at);
        self.regs[at..at + data.len()].copy_from_slice(data);
    }
    /// Set the measurements.
    pub fn measure(&mut self, s: Sample) {
        let v = [
            s.output_mv,
            s.output_ma,
            s.rectifier_mv,
            s.drop_mv,
            s.direct_mv,
            s.junction,
        ];
        for (at, v) in (info::SAMPLE..).step_by(2).zip(v) {
            self.set_info(at, &v.to_le_bytes());
        }
    }
    /// Raise event flags.
    pub fn raise(&mut self, flags: u32) {
        for (at, v) in (info::FLAGS..).zip(flags.to_le_bytes()) {
            let v = self.info(at) | v;
            self.set_info(at, &[v]);
        }
    }
    /// Direct path closed.
    #[must_use]
    pub fn direct(&self) -> bool {
        self.info(info::DIRECT_STATE) & 1 != 0
    }
    /// Coil driven.
    #[must_use]
    pub fn transmitting(&self) -> bool {
        self.info(info::COMMAND) & 1 != 0
    }
    /// Buffered writes in order.
    #[must_use]
    pub fn log(&self) -> &[(u8, Vec<u8>)] {
        &self.log
    }
    /// Program memory.
    #[must_use]
    pub fn memory(&self) -> &[u8] {
        &self.memory
    }
    /// Triggers without ownership and memory writes without access.
    #[must_use]
    pub const fn violations(&self) -> u32 {
        self.violations
    }
    /// Arm or clear a condition.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Remove and restore the supply. Program memory stays.
    pub fn power_cycle(&mut self) {
        self.regs.fill(0);
        self.unlock = 0;
        self.accept = None;
        self.word = None;
        if self.sealed || (self.memory.is_empty() && self.cfg.version.is_some()) {
            self.identify();
        }
    }
    /// Stop answering.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn accept(&mut self) {
        let len = usize::from(self.regs[usize::from(reg::LENGTH)]).min(15);
        let at = self.regs[usize::from(reg::OFFSET)];
        let data = self.regs[1..=len].to_vec();
        self.regs[usize::from(reg::BUSY)] = 0;
        self.set_info(at, &data);
        match at {
            info::DIRECT => {
                let on = data[0] & 1;
                let stuck = match self.fault {
                    Some(Fault::Refuse) => on == 1,
                    Some(Fault::Weld) => on == 0,
                    _ => false,
                };
                if !stuck {
                    self.set_info(info::DIRECT_STATE, &[on]);
                }
            }
            info::CLEAR => {
                for (n, v) in (0..4).zip(&data) {
                    let left = self.info(info::FLAGS + n) & !v;
                    self.set_info(info::FLAGS + n, &[left]);
                }
            }
            info::OUTPUT => self.set_info(info::SAMPLE, &data),
            info::CHECK => {
                let v = if self.memory.is_empty() {
                    self.cfg.version.unwrap_or(0)
                } else if !self.sealed || self.fault == Some(Fault::Damage) {
                    0xff
                } else {
                    !self.memory[self.memory.len() - 12]
                };
                self.set_info(info::VERSION, &[v]);
            }
            _ => {}
        }
        self.log.push((at, data));
    }
    fn store(&mut self, append: bool) {
        if self.unlock != TEST_MODE.len() || self.regs[0x8c] & 3 != 2 {
            self.violations += 1;
            return;
        }
        if append {
            let w = [0x1f, 0x1e, 0x1d, 0x1c].map(|at: usize| self.regs[at]);
            self.memory.extend(w);
        }
        self.regs[0x1b] = 0x80;
        self.word = Some(self.now + self.cfg.word);
    }
    fn written(&mut self, at: u16, v: u8) {
        match at {
            reg::OFFSET => {
                if self.regs[usize::from(reg::BUSY)] != 1 {
                    self.violations += 1;
                }
                if self.fault != Some(Fault::Buffer) {
                    self.accept = Some(self.now + self.cfg.accept);
                }
            }
            0x1f23 => {
                self.unlock = if TEST_MODE.get(self.unlock) == Some(&v) {
                    self.unlock + 1
                } else {
                    usize::from(v == 0)
                };
            }
            0x4918 => {
                let open = v == 0x80
                    && self.regs[0x1002] == 0x88
                    && self.regs[0x90] == 0x40
                    && self.fault != Some(Fault::Locked);
                self.regs[0x8c] = if open { 2 } else { 1 };
            }
            0x19 if v == 1 => self.store(false),
            0x1a if v == 0x5a => {
                self.memory.clear();
                self.sealed = false;
            }
            0x1a => self.sealed = self.memory.len() >= 16,
            0x1f if self.regs[0x1a] == 0x5a => self.store(true),
            0x5008 if v == 3 && self.regs[0x5000] == 1 => {
                self.regs[0x2100..0x2200].fill(0);
                if self.sealed {
                    self.identify();
                }
            }
            _ => {}
        }
    }
}
impl Target for Model {
    fn start(&mut self, read: bool) -> bool {
        self.address = if read { 0 } else { 2 };
        self.presence.is_present()
    }
    fn write(&mut self, v: u8) -> bool {
        if self.address > 0 {
            self.index = (self.index << 8) | u16::from(v);
            self.address -= 1;
            return true;
        }
        let at = self.index;
        self.regs[usize::from(at)] = v;
        self.written(at, v);
        self.index = at.wrapping_add(1);
        true
    }
    fn read(&mut self) -> u8 {
        let v = self.regs[usize::from(self.index)];
        self.index = self.index.wrapping_add(1);
        v
    }
    fn stop(&mut self) {
        self.address = 0;
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        if self.accept.is_some_and(|at| at <= now) {
            self.accept = None;
            self.accept();
        }
        if self.fault != Some(Fault::Word) && self.word.is_some_and(|at| at <= now) {
            self.word = None;
            self.regs[0x1b] = 0;
        }
        [self.accept, self.word]
            .into_iter()
            .flatten()
            .filter(|at| *at > now)
            .min()
    }
}
