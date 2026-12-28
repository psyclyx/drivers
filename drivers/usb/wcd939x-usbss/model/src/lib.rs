//! A paged WCD939x switch on an I²C bus: register file, switch status,
//! standby wake time and surge resets.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::ms};
use i2c::Addr;
use i2c_model::{Target, TargetBus};
use wcd939x_usbss::regs::{self as r, Reg};

const SIZE: usize = 0x500;

/// Chip revision and timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Report version 2.0.
    pub second: bool,
    /// Time to leave standby.
    pub wake: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            second: true,
            wake: ms(10),
        }
    }
}

/// Persistent faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Acknowledge writes to this register without storing them.
    Ignore(Reg),
    /// Do not acknowledge the data byte for this register.
    Nak(Reg),
    /// The oscillator status bit never clears.
    Stuck,
}

/// One switch.
pub struct Switch {
    config: ModelConfig,
    regs: Vec<u8>,
    page: u8,
    offset: u8,
    index: bool,
    presence: sim::Presence,
    now: Instant,
    awake_at: Instant,
    fault: Option<Fault>,
    writes: Vec<(u16, u8)>,
    hot: u32,
}
impl Switch {
    /// A switch after power-on.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        let mut m = Self {
            config,
            regs: vec![0; SIZE],
            page: 0,
            offset: 0,
            index: false,
            presence: sim::Presence::new(0),
            now: Instant::ZERO,
            awake_at: Instant::ZERO,
            fault: None,
            writes: Vec::new(),
            hot: 0,
        };
        m.surge();
        m
    }
    /// Alone on a bus.
    #[must_use]
    pub fn bus(self, addr: Addr) -> TargetBus {
        TargetBus::new().with(addr, self)
    }
    /// Reset every register and the page, as a surge does.
    /// linux: `wcd_usbss_defaults`.
    pub fn surge(&mut self) {
        self.regs.fill(0);
        self.page = 0;
        for (reg, value) in [
            (Reg::PmpOut1, 0x08),
            (Reg::PmpClk, 0x10),
            (Reg::DpEn, 0x04),
            (Reg::DpBias, 0x0f),
            (Reg::DnEn, 0x04),
            (Reg::DnBias, 0x0f),
            (Reg::Mg1En, 0x0a),
            (Reg::Mg1Bias, 0x0f),
            (Reg::Mg2En, 0x0a),
            (Reg::Mg2Bias, 0x0f),
            (Reg::FsmOverride, 0x40),
            (Reg::AuxpThresh, 0x60),
            (Reg::AuxpCtl, 0xc3),
            (Reg::AuxmThresh, 0xa0),
            (Reg::SwitchEnable, 0x98),
            (Reg::SwitchSelect0, 0x14),
            (Reg::FunctionEnable, 0x01),
            (Reg::Equalizer1, 0xc0),
            (Reg::SsCntl, 0x0d),
            (Reg::RatioL, 0x8f),
            (Reg::RatioR, 0x8f),
            (Reg::TapGndL, 0x11),
            (Reg::TapGndR, 0x11),
            (Reg::AudCoefLK5, 0x24),
            (Reg::AudCoefRK5, 0x24),
            (Reg::GndCoefLK2, 0xe7),
            (Reg::GndCoefLK4, 0x72),
            (Reg::GndCoefRK2, 0xe7),
            (Reg::GndCoefRK4, 0x72),
        ] {
            self.set(reg, value);
        }
        self.regs[usize::from(r::CHIP_ID1)] = u8::from(self.config.second);
    }
    /// Stop answering.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Hold a fault, or clear it.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Force a register, as firmware would before the driver starts.
    pub fn set(&mut self, reg: Reg, value: u8) {
        self.regs[usize::from(reg.address())] = value;
    }
    /// A register.
    #[must_use]
    pub fn get(&self, reg: Reg) -> u8 {
        self.regs[usize::from(reg.address())]
    }
    /// Every register the driver knows.
    #[must_use]
    pub fn all(&self) -> Vec<(Reg, u8)> {
        Reg::ALL.iter().map(|&reg| (reg, self.get(reg))).collect()
    }
    /// Acknowledged writes by full address, without page selects.
    #[must_use]
    pub fn writes(&self) -> &[(u16, u8)] {
        &self.writes
    }
    /// Forget the writes.
    pub fn clear_writes(&mut self) {
        self.writes.clear();
    }
    /// D+/D- or AUX positions changed while those switches were closed.
    #[must_use]
    pub const fn hot(&self) -> u32 {
        self.hot
    }
    fn awake(&self) -> bool {
        self.get(Reg::SsCntl) & r::STANDBY == 0 && self.now >= self.awake_at
    }
    fn status(&self) -> u8 {
        if !self.awake() {
            return 0;
        }
        let (enable, select) = (self.get(Reg::SwitchEnable), self.get(Reg::SwitchSelect0));
        let pick = |on: u8, position: u8, first: u8, second: u8| match (
            enable & on != 0,
            select & position != 0,
        ) {
            (false, _) => 0,
            (true, false) => first,
            (true, true) => second,
        };
        pick(0x40, 0x80, 0x08, 0x80) | pick(0x20, 0x40, 0x04, 0x40)
    }
    fn address(&self) -> u16 {
        u16::from_be_bytes([self.page, self.offset])
    }
    fn store(&mut self, value: u8) -> bool {
        if self.offset == r::PAGE {
            self.page = value;
            return true;
        }
        let at = self.address();
        let Some(&reg) = Reg::ALL.iter().find(|x| x.address() == at) else {
            return false;
        };
        if self.fault == Some(Fault::Nak(reg)) {
            return false;
        }
        self.writes.push((at, value));
        if self.fault == Some(Fault::Ignore(reg)) {
            return true;
        }
        let old = self.get(reg);
        match reg {
            Reg::SwitchSelect0 => {
                let closed = self.get(Reg::SwitchEnable);
                let moved = old ^ value;
                self.hot += u32::from(
                    (moved & r::SEL_AUX != 0 && closed & r::EN_AUX != 0)
                        || (moved & r::SEL_DATA != 0 && closed & r::EN_DATA != 0),
                );
            }
            Reg::SsCntl if old & r::STANDBY != 0 && value & r::STANDBY == 0 => {
                self.awake_at = self.now + self.config.wake;
            }
            _ => {}
        }
        self.set(reg, value);
        true
    }
}
impl Target for Switch {
    fn start(&mut self, read: bool) -> bool {
        self.index = !read;
        self.presence.is_present()
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.index {
            self.offset = byte;
            self.index = false;
            return true;
        }
        self.store(byte)
    }
    fn read(&mut self) -> u8 {
        if self.offset == r::PAGE {
            return self.page;
        }
        match self.address() {
            r::SWITCH_STATUS1 => self.status(),
            r::RCO_MISC2 if self.fault == Some(Fault::Stuck) => 0x03,
            r::RCO_MISC2 => 0x01,
            at => self.regs.get(usize::from(at)).copied().unwrap_or(0),
        }
    }
    fn stop(&mut self) {}
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        None
    }
}
