//! I²C target for BQ25600 profile and fault handling.
#![forbid(unsafe_code)]
use bq25600::{Config, Ovp, Profile, Watchdog, wire};
use i2c_model::Target;

/// Synthetic charger configuration.
pub const CONFIG: Config = Config {
    addr: i2c::Addr::new(0x6b),
    profile: Profile {
        battery_mv: 4208,
        charge_ma: 900,
        input_ma: 1200,
        input_mv: 4400,
        ovp: Ovp::V6_5,
        precharge_ma: 120,
        termination_ma: None,
        watchdog: Watchdog::S80,
    },
};
/// Target identity and initial state.
#[derive(Debug, Default, Clone, Copy)]
pub struct ModelConfig {
    /// REG0B low seven bits.
    pub id: u8,
    /// Start in boost mode.
    pub otg: bool,
}
/// One-shot register event.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Discard a write but ACK it.
    Discard(u8),
    /// Refuse a write.
    Reject(u8),
    /// Finish source detection on the next active status read. Replace
    /// IINDPM with this five-bit code as PG rises (SLUSDA2B §9.3.3.3).
    Source(u8),
}
/// Register target with a separate fault latch.
pub struct Charger {
    /// Registers, including live status.
    pub reg: [u8; 12],
    /// Accepted writes in bus order.
    pub writes: Vec<(u8, u8)>,
    /// Watchdog reset pulses.
    pub kicks: usize,
    latched: u8,
    fault: Option<Fault>,
    index: bool,
    ptr: u8,
}
impl Default for Charger {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Charger {
    /// Start with charging enabled, a latched status of zero and PG high.
    pub fn new(cfg: ModelConfig) -> Self {
        let power = 0x0a | if cfg.otg { 0x20 } else { 0x10 };
        Self {
            reg: [
                0x17,
                power,
                0xa2,
                0x22,
                0x58,
                0x9a,
                0x66,
                0,
                0x64,
                0,
                0x80,
                cfg.id & 0x7f,
            ],
            latched: 0,
            writes: Vec::new(),
            kicks: 0,
            fault: None,
            index: false,
            ptr: 0,
        }
    }
    /// Arm the next matching register event.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Latch a transient fault and set the present state independently.
    pub fn alarm(&mut self, history: u8, live: u8) {
        self.latched |= history;
        self.reg[wire::FAULT as usize] = live;
    }
    /// Requested charging with input connected.
    pub fn enabled(&self) -> bool {
        self.reg[0] & 0x80 == 0 && self.reg[1] & 16 != 0
    }
}
impl Target for Charger {
    fn start(&mut self, read: bool) -> bool {
        self.index = !read;
        true
    }
    fn write(&mut self, value: u8) -> bool {
        if self.index {
            self.index = false;
            self.ptr = value;
            return usize::from(value) < self.reg.len();
        }
        let reg = self.ptr;
        if reg > 7 {
            return false;
        }
        self.ptr += 1;
        match self.fault {
            Some(Fault::Discard(r)) if r == reg => {
                self.fault = None;
                return true;
            }
            Some(Fault::Reject(r)) if r == reg => {
                self.fault = None;
                return false;
            }
            _ => {}
        }
        self.writes.push((reg, value));
        self.reg[reg as usize] = if reg == wire::POWER {
            self.kicks += usize::from(value & 64 != 0);
            value & !64
        } else {
            value
        };
        self.reg[8] = (self.reg[8] & !0x18) | if self.enabled() { 0x10 } else { 0 };
        true
    }
    fn read(&mut self) -> u8 {
        let reg = self.ptr;
        self.ptr = self.ptr.wrapping_add(1);
        if reg == wire::STATUS
            && self.enabled()
            && let Some(Fault::Source(code)) = self.fault
        {
            self.fault = None;
            self.reg[0] = (self.reg[0] & !31) | (code & 31);
            self.reg[8] |= 4;
        }
        if reg == wire::FAULT && self.latched != 0 {
            return core::mem::take(&mut self.latched);
        }
        self.reg.get(reg as usize).copied().unwrap_or(0xff)
    }
    fn stop(&mut self) {}
    fn irq_asserted(&self) -> bool {
        self.latched != 0
    }
}
