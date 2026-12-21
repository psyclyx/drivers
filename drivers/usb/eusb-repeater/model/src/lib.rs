//! One eUSB2 repeater target with a VDD33 readiness deadline.
#![forbid(unsafe_code)]
use core::time::Duration;
use eusb_repeater::regs as r;
use hw::{Instant, time::ms};
use i2c::Addr;
use i2c_model::{Indexed, Registers, Target, TargetBus};

/// Reset defaults and the time before the target acknowledges.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Time from rail enable.
    pub ready: Duration,
    /// Value of the read-only revision register.
    pub revision: u8,
    /// Initial global control register.
    pub global: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            ready: ms(3),
            revision: 0x08,
            global: 0x41,
        }
    }
}

/// Faults on register writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// ACK without changing the addressed byte.
    Ignore(u8),
    /// NACK every write to the selected byte.
    Nak(u8),
}

struct File {
    bytes: [u8; 256],
    writes: Vec<(u8, u8)>,
    fault: Option<Fault>,
}
impl Registers<1> for File {
    fn read(&mut self, address: u8) -> [u8; 1] {
        [self.bytes[usize::from(address)]]
    }
    fn write(&mut self, address: u8, value: [u8; 1]) -> bool {
        if matches!(address, r::REV_ID | r::BC_STATUS_1) || self.fault == Some(Fault::Nak(address))
        {
            return false;
        }
        self.writes.push((address, value[0]));
        if self.fault != Some(Fault::Ignore(address)) {
            self.bytes[usize::from(address)] = value[0];
        }
        true
    }
}

/// Register-file target for [`TargetBus`].
pub struct Repeater {
    config: ModelConfig,
    file: Indexed<File>,
    presence: sim::Presence,
    now: Instant,
    ready_at: Option<Instant>,
    early: u32,
}

impl Repeater {
    /// VDD33 was enabled at time zero.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        let file = File {
            bytes: [0; 256],
            writes: Vec::new(),
            fault: None,
        };
        let mut m = Self {
            config,
            file: Indexed::new(file),
            presence: sim::Presence::new(0),
            now: Instant::ZERO,
            ready_at: None,
            early: 0,
        };
        m.supply(Instant::ZERO, true);
        m
    }
    /// Original settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Attach this target to an otherwise empty bus.
    #[must_use]
    pub fn bus(self, addr: Addr) -> TargetBus {
        TargetBus::new().with(addr, self)
    }
    /// Supply change with power-on defaults.
    pub fn supply(&mut self, now: Instant, on: bool) {
        self.now = now;
        self.ready_at = on.then_some(now + self.config.ready);
        if on {
            self.file.device.bytes = [0; 256];
            self.set(r::REV_ID, self.config.revision);
            self.set(r::I2C_GLOBAL_CONFIG, self.config.global);
        }
    }
    /// Unexpected removal. All further addresses NACK.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Hold one register in a fault state.
    pub fn inject(&mut self, f: Fault) {
        self.file.device.fault = Some(f);
    }
    /// Remove a register fault.
    pub fn clear(&mut self) {
        self.file.device.fault = None;
    }
    /// Override one register.
    pub fn set(&mut self, reg: u8, value: u8) {
        self.file.device.bytes[usize::from(reg)] = value;
    }
    /// Current register state.
    #[must_use]
    pub fn get(&self, reg: u8) -> u8 {
        self.file.device.bytes[usize::from(reg)]
    }
    /// Acknowledged register writes including those ignored by a fault.
    #[must_use]
    pub fn writes(&self) -> &[(u8, u8)] {
        &self.file.device.writes
    }
    /// Starts attempted while off or before readiness.
    #[must_use]
    pub const fn early(&self) -> u32 {
        self.early
    }
}
impl Target for Repeater {
    fn start(&mut self, read: bool) -> bool {
        if self.ready_at.is_none_or(|at| self.now < at) {
            self.early = self.early.saturating_add(1);
            return false;
        }
        self.presence.is_present() && self.file.start(read)
    }
    fn read(&mut self) -> u8 {
        self.file.read()
    }
    fn write(&mut self, byte: u8) -> bool {
        self.file.write(byte)
    }
    fn stop(&mut self) {
        self.file.stop();
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        None
    }
}
