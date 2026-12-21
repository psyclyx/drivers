//! I²C target for RT6160 power cycles, control and VSEL readback.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use hw::{Instant, time::us};
use i2c_model::{Indexed, Registers, Target};
use rt6160::wire;
use sim::Presence;

/// Reset values of writable registers and chip ID.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// DEVID.
    pub id: u8,
    /// CNTL, including unused bits.
    pub control: u8,
    /// VSELL.
    pub low: u8,
    /// VSELH.
    pub high: u8,
    /// I²C unavailable after EN assertion for this period.
    pub ready: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: wire::VENDOR_ID,
            control: 0,
            low: 0,
            high: 0,
            ready: us(100),
        }
    }
}

/// Injected bus or output condition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// ACK the next matching write but leave the register untouched.
    Discard(u8),
    /// NACK the next matching write.
    Reject(u8),
    /// Replace the live STATUS bits.
    Status(u8),
}

struct RegisterFile {
    data: [u8; 6],
    fault: Option<Fault>,
    writes: Vec<(u8, u8)>,
}
impl RegisterFile {
    fn reset(&mut self, cfg: ModelConfig) {
        self.data = [0, cfg.control, 0, cfg.id, cfg.low, cfg.high];
        self.fault = None;
    }
}
impl Registers<1> for RegisterFile {
    fn read(&mut self, address: u8) -> [u8; 1] {
        [self.data.get(usize::from(address)).copied().unwrap_or(0xff)]
    }
    fn write(&mut self, address: u8, value: [u8; 1]) -> bool {
        if self.fault == Some(Fault::Reject(address)) {
            self.fault = None;
            return false;
        }
        let mask = match address {
            wire::CNTL => 0x0b,
            wire::VSELL | wire::VSELH => 0x7f,
            _ => return false,
        };
        self.writes.push((address, value[0]));
        if self.fault == Some(Fault::Discard(address)) {
            self.fault = None;
            return true;
        }
        let r = &mut self.data[usize::from(address)];
        *r = (*r & !mask) | (value[0] & mask);
        true
    }
}

/// Target with an external enable input, startup delay and volatile status.
pub struct RegulatorModel {
    cfg: ModelConfig,
    regs: Indexed<RegisterFile>,
    enabled: bool,
    now: Instant,
    ready: Instant,
    presence: Presence,
}

impl RegulatorModel {
    /// EN starts high at simulated time zero.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut file = RegisterFile {
            data: [0; 6],
            fault: None,
            writes: Vec::new(),
        };
        file.reset(cfg);
        Self {
            cfg,
            regs: Indexed::new(file),
            enabled: true,
            now: Instant::ZERO,
            ready: Instant::ZERO + cfg.ready,
            presence: Presence::new(0),
        }
    }
    /// Power-on configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Change logical EN, resetting volatile settings on power loss.
    pub fn power(&mut self, enabled: bool, now: Instant) {
        if !enabled {
            self.regs.device.reset(self.cfg);
        } else if !self.enabled {
            self.ready = now + self.cfg.ready;
        }
        self.enabled = enabled;
        self.now = now;
    }
    /// Register contents.
    #[must_use]
    pub const fn raw(&self) -> &[u8; 6] {
        &self.regs.device.data
    }
    /// ACKed writes in bus order.
    #[must_use]
    pub fn writes(&self) -> &[(u8, u8)] {
        &self.regs.device.writes
    }
    /// Latch a status or fail a matching write.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Status(v) => self.regs.device.data[usize::from(wire::STATUS)] = v,
            _ => self.regs.device.fault = Some(f),
        }
    }
    /// Ignore further address phases.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Target for RegulatorModel {
    fn start(&mut self, read: bool) -> bool {
        self.presence.is_present()
            && self.enabled
            && self.ready <= self.now
            && self.regs.start(read)
    }
    fn read(&mut self) -> u8 {
        self.regs.read()
    }
    fn write(&mut self, byte: u8) -> bool {
        self.regs.write(byte)
    }
    fn stop(&mut self) {
        self.regs.stop();
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        (self.enabled && now < self.ready).then_some(self.ready)
    }
}
