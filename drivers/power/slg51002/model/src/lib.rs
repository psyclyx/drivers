//! SLG51002 I²C register model with startup delays, read-to-clear
//! events, protected-access checks and asynchronous VOUT_OK transitions.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use hw::{
    Instant,
    time::{ms, us},
};
use i2c_model::Target;
use sim::Presence;
use slg51002::{Mode, Rail, Revision, regs};

/// Configuration independent of the controller's view.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Reported product pattern.
    pub revision: Revision,
    /// Matrix behavior.
    pub mode: Mode,
    /// MINV and MAXV values, one pair per rail.
    pub limits: [[u8; 2]; 8],
    /// LDO5 and LDO6 bypass selection.
    pub bypass: u8,
    /// Initial matrix bits.
    pub enabled: u8,
    /// Latched boot cause.
    pub history: u8,
    /// Initial interval with no I²C acknowledgement.
    pub startup: Duration,
    /// Time after enable or voltage change until VOUT_OK.
    pub regulation: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revision: Revision::Ab,
            mode: Mode::LdoGpio,
            limits: [[0, 0xff]; 8],
            bypass: 0,
            enabled: 0,
            history: 1 << 5,
            startup: ms(10),
            regulation: us(250),
        }
    }
}

/// Errors and physical conditions available to the test harness.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Ignore the next complete protected access command.
    Open,
    /// Fail the next protected-mode exit.
    Close,
    /// NACK a matching write once.
    Reject(u16),
    /// Acknowledge a matching write without applying it.
    Discard(u16),
    /// NACK the read address phase for one matching register.
    Read(u16),
    /// Keep a channel from reaching VOUT_OK.
    NoRegulation(Rail, bool),
    /// Change the live current limit and latch an event on assertion.
    OverCurrent(Rail, bool),
    /// Set the thermal warning level and latch an event on assertion.
    Temperature(bool),
    /// Matrix event.
    Matrix,
    /// OTP CRC event.
    Otp,
}

/// One target reachable on an `i2c_model::TargetBus`.
pub struct PmicModel {
    cfg: ModelConfig,
    presence: Presence,
    bank: Vec<u8>,
    now: Instant,
    startup: Instant,
    due: [Option<Instant>; 8],
    held: u8,
    pointer: u16,
    prefix: u8,
    command: u8,
    fault: Option<Fault>,
    writes: Vec<(u16, u8)>,
}
impl PmicModel {
    /// Reset at time zero, with MINV as the initial voltage code.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(0),
            bank: vec![0; 0x7830],
            now: Instant::ZERO,
            startup: Instant::ZERO + cfg.startup,
            due: [None; 8],
            held: 0,
            pointer: 0,
            prefix: 0,
            command: 0,
            fault: None,
            writes: Vec::new(),
        };
        let id = cfg.revision.id().to_le_bytes();
        m.bank[0x1105..0x1108].copy_from_slice(&id[..3]);
        m.set(regs::SYSCTL_FAULT_LOG1, cfg.history);
        for rail in Rail::ALL {
            let r = rail.regs();
            let [lo, hi] = cfg.limits[rail as usize];
            m.set(r.minv, lo);
            m.set(r.minv + 1, hi);
            m.set(r.vsel, lo);
            m.set(r.actual, lo);
            if rail.can_bypass() && cfg.bypass & rail.bit() != 0 {
                m.set(r.trim2, 1);
            }
        }
        m.matrix(cfg.enabled);
        m
    }
    /// Power-on configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Reset registers while preserving the I²C write log.
    pub fn power_cycle(&mut self, now: Instant) {
        let log = core::mem::take(&mut self.writes);
        *self = Self::new(self.cfg);
        self.now = now;
        self.startup = now + self.cfg.startup;
        for at in self.due.iter_mut().flatten() {
            *at = now + self.cfg.regulation;
        }
        self.writes = log;
    }
    /// Inspect without triggering read-to-clear.
    #[must_use]
    pub fn raw(&self, address: u16) -> u8 {
        self.bank.get(usize::from(address)).copied().unwrap_or(0xff)
    }
    /// Accepted register writes in order.
    #[must_use]
    pub fn writes(&self) -> &[(u16, u8)] {
        &self.writes
    }
    /// Test access currently enabled.
    #[must_use]
    pub fn protected(&self) -> bool {
        self.raw(regs::SYSCTL_TEST_EN) & regs::TEST_EN_ON != 0
    }
    /// Supply sampled GPIO input levels.
    pub fn inputs(&mut self, samples: u8) {
        self.set(regs::IO_GPIO_STATUS, samples & 0x3f);
    }
    /// NACK future address phases.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Add a physical fault or fail the next matching transfer.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::NoRegulation(rail, on) => {
                self.held = replace(self.held, rail.bit(), on);
                if on {
                    self.regulating(rail, false);
                } else if self.raw(regs::SYSCTL_MATRIX_CONF_A) & rail.bit() != 0 {
                    self.schedule(rail);
                }
            }
            Fault::OverCurrent(rail, on) => {
                let r = rail.regs();
                self.set(r.status, replace(self.raw(r.status), regs::ILIM, on));
                if on {
                    self.latch(r.event, regs::ILIM);
                }
            }
            Fault::Temperature(on) => {
                self.set(
                    regs::SYSCTL_STATUS,
                    replace(self.raw(regs::SYSCTL_STATUS), regs::HIGH_TEMP, on),
                );
                if on {
                    self.latch(regs::SYSCTL_EVENT, regs::HIGH_TEMP);
                }
            }
            Fault::Matrix => self.latch(regs::SYSCTL_EVENT, regs::MATRIX_EVENT),
            Fault::Otp => self.latch(regs::OTP_EVENT, regs::OTP_CRC),
            _ => self.fault = Some(f),
        }
    }

    fn latch(&mut self, reg: u16, bits: u8) {
        self.set(reg, self.raw(reg) | bits);
    }
    fn set(&mut self, address: u16, value: u8) {
        self.bank[usize::from(address)] = value;
    }
    fn consume(&mut self, f: Fault) -> bool {
        if self.fault == Some(f) {
            self.fault = None;
            true
        } else {
            false
        }
    }

    fn regulating(&mut self, rail: Rail, on: bool) {
        let r = rail.regs();
        let old = self.raw(r.status);
        let next = replace(old, regs::VOUT_OK, on);
        if next != old {
            self.latch(r.event, regs::VOUT_OK);
        }
        if on {
            self.set(r.actual, self.raw(r.vsel));
        }
        self.set(r.status, next);
    }

    fn schedule(&mut self, rail: Rail) {
        self.regulating(rail, false);
        self.due[rail as usize] = Some(self.now + self.cfg.regulation);
    }
    fn matrix(&mut self, next: u8) {
        let changed = next ^ self.raw(regs::SYSCTL_MATRIX_CONF_A);
        self.set(regs::SYSCTL_MATRIX_CONF_A, next);
        if self.cfg.mode.has_ldos() {
            for rail in Rail::ALL {
                if changed & rail.bit() == 0 {
                    continue;
                }
                if next & rail.bit() != 0 {
                    self.schedule(rail);
                } else {
                    self.due[rail as usize] = None;
                    self.regulating(rail, false);
                }
            }
        }
    }

    fn command_byte(&mut self, address: u16, value: u8) -> bool {
        const SEQUENCE: [u8; 4] = [0x45, 0x53, 0x54, 0x4d];
        let lane = (address - regs::SW_TEST_MODE_1) as u8;
        if lane != self.command || value != SEQUENCE[usize::from(lane)] {
            self.command = 0;
            return false;
        }
        self.command += 1;
        if self.command == 4 {
            self.command = 0;
            if !self.consume(Fault::Open) {
                self.set(regs::SYSCTL_TEST_EN, regs::TEST_EN_ON);
            }
        }
        true
    }

    fn accept(&mut self, address: u16, value: u8) -> bool {
        if self.consume(Fault::Reject(address)) {
            return false;
        }
        if self.consume(Fault::Discard(address)) {
            return true;
        }
        match address {
            0x111a..=0x111d => return self.command_byte(address, value),
            regs::SYSCTL_TEST_EN if value == 0 => {
                if self.consume(Fault::Close) {
                    return false;
                }
            }
            regs::SYSCTL_MATRIX_CONF_A => {
                self.matrix(value);
                return true;
            }
            regs::SYSCTL_IRQ_MASK | regs::OTP_IRQ_MASK => {}
            0x1710..=0x1713 if self.cfg.revision == Revision::Ab => {}
            0x110e
            | 0x1111
            | 0x1112
            | 0x1133
            | 0x1500..=0x1505
            | 0x1507..=0x150b
            | 0x1600..=0x160b
            | 0x1700..=0x173f
            | 0x1900..=0x1916
                if self.protected() => {}
            _ => {
                for rail in Rail::ALL {
                    let r = rail.regs();
                    if address == r.vsel {
                        let [low, high] = self.cfg.limits[rail as usize];
                        if !(low..=high).contains(&value) {
                            return false;
                        }
                        self.set(address, value);
                        if self.raw(regs::SYSCTL_MATRIX_CONF_A) & rail.bit() != 0 {
                            self.schedule(rail);
                        }
                        return true;
                    }
                    if address == r.mask
                        || self.protected()
                            && [r.conf1, r.conf2, r.trim2, r.actual + 1].contains(&address)
                    {
                        self.set(address, value);
                        return true;
                    }
                }
                return false;
            }
        }
        self.set(address, value);
        true
    }
}
fn replace(raw: u8, mask: u8, on: bool) -> u8 {
    if on { raw | mask } else { raw & !mask }
}

impl Target for PmicModel {
    fn start(&mut self, read: bool) -> bool {
        if !self.presence.is_present() || self.now < self.startup {
            return false;
        }
        if read {
            if self.consume(Fault::Read(self.pointer)) {
                return false;
            }
        } else {
            self.prefix = 2;
            self.pointer = 0;
            self.command = 0;
        }
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.prefix != 0 {
            self.pointer = (self.pointer << 8) | u16::from(byte);
            self.prefix -= 1;
            return true;
        }
        let addr = self.pointer;
        if !self.accept(addr, byte) {
            return false;
        }
        self.writes.push((addr, byte));
        self.pointer = self.pointer.wrapping_add(1);
        true
    }
    fn read(&mut self) -> u8 {
        let addr = self.pointer;
        let byte = self.raw(addr);
        if matches!(
            addr,
            regs::SYSCTL_FAULT_LOG1 | regs::SYSCTL_EVENT | regs::OTP_EVENT
        ) || Rail::ALL.iter().any(|rail| rail.regs().event == addr)
        {
            self.set(addr, 0);
        }
        self.pointer = self.pointer.wrapping_add(1);
        byte
    }
    fn stop(&mut self) {
        self.command = 0;
        self.prefix = 0;
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.raw(regs::SYSCTL_EVENT) & !self.raw(regs::SYSCTL_IRQ_MASK) != 0
                || self.raw(regs::OTP_EVENT) & !self.raw(regs::OTP_IRQ_MASK) != 0
                || Rail::ALL.iter().any(|rail| {
                    let r = rail.regs();
                    self.raw(r.event) & !self.raw(r.mask) & regs::ILIM != 0
                }))
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        for rail in Rail::ALL {
            if self.due[rail as usize].is_some_and(|t| now >= t) {
                self.due[rail as usize] = None;
                if self.held & rail.bit() == 0 {
                    self.regulating(rail, true);
                }
            }
        }
        self.due.iter().flatten().copied().min()
    }
}
