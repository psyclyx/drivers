//! TOF8806 target: power states, bootloader and ROM application, the
//! command handshake, periodic results and the calibration.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use hw::{
    Instant,
    time::{ms, us},
};
use i2c_model::Target;
use sim::Presence;
use tof8806::wire;

/// Silicon and scene.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Raw ID register.
    pub id: u8,
    /// Serial number reported by the application.
    pub serial: u32,
    /// Oscillator error in parts per million.
    pub drift_ppm: i32,
    /// True distance in mm.
    pub distance_mm: u16,
    /// Wake-up until the processor is ready.
    pub wake: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: 0x09,
            serial: 0x1234_5678,
            drift_ppm: 0,
            distance_mm: 640,
            wake: us(500),
        }
    }
}

/// Injected behaviour.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The processor never becomes ready.
    Asleep,
    /// The application rejects this command.
    Refuse(u8),
    /// The application never takes this command.
    Ignore(u8),
    /// The next result page holds another content.
    Content(u8),
    /// Results stop.
    Dark,
}

/// Calibration record the model measures.
pub const MEASURED: [u8; 14] = [0x42, 0x31, 0x05, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 0x11];

/// The ranging chip on the bus.
pub struct TofModel {
    cfg: ModelConfig,
    regs: [u8; 256],
    pointer: u8,
    index: bool,
    presence: Presence,
    hwen: bool,
    now: Instant,
    boot: Option<Instant>,
    app: Option<Instant>,
    command: Option<(Instant, u8)>,
    result: Option<(Instant, Option<Duration>)>,
    calibration: Option<Instant>,
    limits: [u8; 5],
    loads: [u8; 25],
    commands: Vec<u8>,
    number: u8,
    fault: Option<Fault>,
}

impl TofModel {
    /// Enable line high at time zero.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            regs: [0; 256],
            pointer: 0,
            index: false,
            presence: Presence::new(0),
            hwen: false,
            now: Instant::ZERO,
            boot: None,
            app: None,
            command: None,
            result: None,
            calibration: None,
            limits: [0; 5],
            loads: [0; 25],
            commands: Vec::new(),
            number: 0,
            fault: None,
        };
        m.power(true, Instant::ZERO);
        m
    }
    /// Change the enable line. Rising restores reset values.
    pub fn power(&mut self, on: bool, now: Instant) {
        self.now = now;
        if on && !self.hwen {
            self.regs = [0; 256];
            self.regs[0] = 0x80;
            self.regs[usize::from(wire::ID)] = self.cfg.id;
            self.regs[usize::from(wire::ID) + 1] = 1;
            self.regs[usize::from(wire::ENABLE)] = wire::PON;
            self.boot = Some(now + self.cfg.wake);
        }
        if !on {
            self.quiet();
        }
        self.hwen = on;
    }
    fn quiet(&mut self) {
        self.boot = None;
        self.app = None;
        self.command = None;
        self.result = None;
        self.calibration = None;
    }
    /// Set a fault.
    pub fn inject(&mut self, f: Option<Fault>) {
        self.fault = f;
    }
    /// Move the object.
    pub fn scene(&mut self, mm: u16) {
        self.cfg.distance_mm = mm;
    }
    /// Never answer again.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Commands the application took, in order.
    #[must_use]
    pub fn commands(&self) -> &[u8] {
        &self.commands
    }
    /// Calibration and state present on the page at the last measurement.
    #[must_use]
    pub const fn loads(&self) -> &[u8; 25] {
        &self.loads
    }
    /// The register file.
    #[must_use]
    pub const fn raw(&self) -> &[u8; 256] {
        &self.regs
    }
    /// The laser is running.
    #[must_use]
    pub const fn measuring(&self) -> bool {
        self.result.is_some() || self.calibration.is_some()
    }

    fn reg(&self, r: u8) -> u8 {
        self.regs[usize::from(r)]
    }
    fn page(&mut self, content: u8, data: &[u8]) {
        self.regs[usize::from(wire::STATE)] = 1;
        self.regs[usize::from(wire::STATE) + 1] = 0;
        self.regs[usize::from(wire::CONTENT)] = content;
        let tid = usize::from(wire::CONTENT) + 1;
        self.regs[tid] = self.regs[tid].wrapping_add(1);
        let at = usize::from(wire::PAGE);
        self.regs[at..at + data.len()].copy_from_slice(data);
    }
    fn integration(&self) -> Duration {
        let n = u64::from(u16::from_le_bytes([self.reg(0x0e), self.reg(0x0f)]));
        // 18.8 MHz at the halved clock.
        us(n * 10_000 / 188)
    }
    fn take(&mut self, at: Instant, cmd: u8) {
        if self.fault == Some(Fault::Refuse(cmd)) {
            self.regs[usize::from(wire::STATE)] = wire::STATE_ERROR;
            self.regs[usize::from(wire::STATE) + 1] = 0x0f;
            return;
        }
        self.commands.push(cmd);
        self.regs[usize::from(wire::COMMAND)] = 0;
        self.regs[usize::from(wire::PREVIOUS)] = cmd;
        match cmd {
            wire::CMD_MEASURE => {
                self.loads = [0; 25];
                if self.reg(8) & 3 == 3 {
                    let at = usize::from(wire::PAGE);
                    self.loads.copy_from_slice(&self.regs[at..at + 25]);
                }
                let period = u64::from(self.reg(0x0d));
                let run = self.integration();
                self.result = Some((at + run, (period != 0).then(|| ms(period).max(run))));
            }
            wire::CMD_CALIBRATE => {
                self.result = None;
                self.calibration = Some(at + self.integration());
            }
            wire::CMD_SERIAL => {
                let mut data = [0; 12];
                data[8..].copy_from_slice(&self.cfg.serial.to_le_bytes());
                self.page(cmd, &data);
            }
            wire::CMD_WRITE_CONFIG => {
                self.limits.copy_from_slice(&self.regs[0x0b..0x10]);
            }
            wire::CMD_READ_CONFIG => {
                let l = self.limits;
                self.page(cmd, &l);
            }
            wire::CMD_STOP => {
                self.result = None;
                self.calibration = None;
            }
            _ => {}
        }
    }
    /// Chip ticks: 4.7 per µs, with the oscillator error.
    fn ticks(&self, at: Instant) -> u32 {
        let ns = i128::from(at.as_nanos());
        let scaled = ns * 47 * (1_000_000 + i128::from(self.cfg.drift_ppm)) / 10_000_000_000;
        let low = scaled.rem_euclid(1 << 32);
        u32::try_from(low).unwrap_or(0) | 1
    }
    fn publish(&mut self, at: Instant) {
        self.number = self.number.wrapping_add(1);
        // A fast oscillator shortens the measured distance.
        let mm = i64::from(self.cfg.distance_mm) * (1_000_000 + i64::from(self.cfg.drift_ppm))
            / 1_000_000;
        let mm = u16::try_from(mm).unwrap_or(u16::MAX);
        let mut d = [0; 30];
        d[0] = self.number;
        d[1] = 40;
        d[2..4].copy_from_slice(&mm.to_le_bytes());
        d[4..8].copy_from_slice(&self.ticks(at).to_le_bytes());
        d[8..19].copy_from_slice(&[2, 61, self.number, 0, 25, 127, 1, 2, 3, 4, 5]);
        d[19] = 25;
        d[20..24].copy_from_slice(&1000u32.to_le_bytes());
        d[24..28].copy_from_slice(&2000u32.to_le_bytes());
        d[28..30].copy_from_slice(&77u16.to_le_bytes());
        let content = match self.fault {
            Some(Fault::Content(c)) => c,
            _ => wire::CONTENT_RESULT,
        };
        self.page(content, &d);
        self.regs[usize::from(wire::INT_STATUS)] |= wire::INT_RESULT;
    }
    fn due(&self) -> Option<Instant> {
        [
            self.boot,
            self.app,
            self.command.map(|c| c.0),
            self.result.map(|r| r.0),
            self.calibration,
        ]
        .into_iter()
        .flatten()
        .min()
    }
    fn advance(&mut self, now: Instant) {
        while let Some(at) = self.due().filter(|t| *t <= now) {
            if self.boot == Some(at) {
                self.boot = None;
                if self.fault != Some(Fault::Asleep) {
                    self.regs[usize::from(wire::ENABLE)] |= wire::CPU_READY;
                }
            } else if self.app == Some(at) {
                self.app = None;
                self.regs[0] = wire::APPLICATION;
                self.regs[1] = 4;
                self.regs[usize::from(wire::VERSION_MINOR)] = 1;
            } else if let Some((_, c)) = self.command.filter(|c| c.0 == at) {
                self.command = None;
                self.take(at, c);
            } else if let Some((_, period)) = self.result.filter(|r| r.0 == at) {
                self.result = period.map(|p| (at + p, period));
                if self.fault != Some(Fault::Dark) {
                    self.publish(at);
                }
            } else {
                self.calibration = None;
                if self.fault != Some(Fault::Dark) {
                    self.page(wire::CMD_CALIBRATE, &MEASURED);
                    self.regs[usize::from(wire::INT_STATUS)] |= wire::INT_RESULT;
                }
            }
        }
        self.now = now;
    }
    fn program(&mut self, r: u8, v: u8) {
        let awake = self.reg(wire::ENABLE) & wire::CPU_READY != 0;
        match r {
            wire::ENABLE => {
                let e = usize::from(r);
                if v & wire::PON == 0 {
                    self.quiet();
                    self.regs[e] = 0;
                } else if !awake {
                    self.regs[e] = wire::PON;
                    self.boot = Some(self.now + self.cfg.wake);
                }
            }
            wire::INT_STATUS => self.regs[usize::from(r)] &= !v,
            _ if !awake && r < 0xe0 => {}
            wire::REQ_APP if v == wire::APPLICATION => self.app = Some(self.now + ms(2)),
            wire::COMMAND => {
                self.regs[usize::from(r)] = v;
                if self.regs[0] == wire::APPLICATION && self.fault != Some(Fault::Ignore(v)) {
                    self.command = Some((self.now + us(150), v));
                }
            }
            wire::ID | wire::APP_ID | wire::PREVIOUS => {}
            _ => self.regs[usize::from(r)] = v,
        }
    }
}

impl Target for TofModel {
    fn start(&mut self, read: bool) -> bool {
        self.index = !read;
        self.hwen && self.presence.is_present()
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.index {
            self.pointer = byte;
            self.index = false;
        } else {
            self.program(self.pointer, byte);
            self.pointer = self.pointer.wrapping_add(1);
        }
        true
    }
    fn read(&mut self) -> u8 {
        let v = self.reg(self.pointer);
        self.pointer = self.pointer.wrapping_add(1);
        v
    }
    fn stop(&mut self) {
        self.index = false;
    }
    fn irq_asserted(&self) -> bool {
        self.reg(wire::INT_STATUS) & self.reg(wire::INT_ENABLE) != 0
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.advance(now);
        self.due()
    }
}
