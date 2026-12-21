//! A single service processor behind four independent I²C targets.
//! Synthetic packets have position-dependent bytes so omitted, duplicated
//! and transposed VIMON page writes cause a command rejection.
use crate::{Bytes, CHG, FG, Monitor, PMIC, VI, Words};
use core::{cell::RefCell, cmp::Ordering};
use hw::Instant;
use i2c_model::{Indexed, Registers, TargetBus};
use std::rc::Rc;
/// Test image geometry and initial PMIC conditions.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Count of data packets.
    pub packets: u16,
    /// Average cell voltage code.
    pub voltage: u16,
    /// CHG_DETAILS_00.
    pub input: u8,
    /// Device-reported CRC.
    pub crc: u16,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            packets: 21,
            voltage: 54_000,
            input: 0x60,
            crc: 0x9fa6,
        }
    }
}
impl ModelConfig {
    /// Generate a synthetic binary with a 3.9 header.
    pub fn image(self) -> Vec<u8> {
        let mut image = vec![0; 8];
        image[6..].copy_from_slice(&[9, 3]);
        image.extend(
            (0..(usize::from(self.packets) + 3) * 42).map(|i| (i ^ (i >> 7) ^ (i >> 12)) as u8),
        );
        image
    }
}
/// Hardware events.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject one command opcode with the provided status.
    Reject(u8, u8),
    /// Keep the response byte busy.
    Busy,
    /// Do not acknowledge the first CPU reboot.
    NoPor,
    /// Prevent post-update boot.
    Boot,
    /// Return a failed application status.
    Invalid,
    /// Remain on the previous firmware.
    Old,
    /// Halt the gauge timer.
    Timer,
    /// Refuse re-locking.
    Lock,
    /// Fail the following write to a port and register.
    Nak(i2c::Addr, u8),
}
struct State {
    cfg: ModelConfig,
    image: Vec<u8>,
    fault: Option<Injection>,
    pmic: Bytes,
    chg: Bytes,
    fg: Words,
    vi: Monitor,
    data: Vec<u8>,
    offset: usize,
    armed: bool,
    granted: bool,
    resets: usize,
    commands: Vec<u8>,
    pages: Vec<u16>,
}
impl State {
    fn ack(&mut self, port: i2c::Addr, r: u8) -> bool {
        if self.fault == Some(Injection::Nak(port, r)) {
            self.fault = None;
            false
        } else {
            true
        }
    }
    fn allowed(&self) -> bool {
        self.chg.reg[0xbc] & 0x2f == 9
            && self.fg.reg[0xff] & 0x0e == 0
            && !self.vi.armed
            && self.vi.masked
    }
    fn opcode(&mut self, v: u8) {
        self.commands.push(v);
        self.pmic.reg[0xb1] = 0xff;
        if v == 0 {
            return;
        }
        if let Some(Injection::Reject(op, status)) = self.fault
            && op == v
        {
            self.pmic.reg[0xb1] = status;
            return;
        }
        if !self.allowed() || !self.armed {
            self.pmic.reg[0xb1] = 0xf1;
            return;
        }
        if self.fault == Some(Injection::Busy) {
            return;
        }
        if v == 0x70 {
            self.offset = 8;
            self.data.clear();
            self.pmic.reg[0xb1] = 0xf0;
            return;
        }
        let bytes = self.image.len() - 84;
        let (op, want) = match self.offset.cmp(&bytes) {
            Ordering::Less => (0x72, (bytes - self.offset).min(840)),
            Ordering::Equal => (0x77, 42),
            Ordering::Greater => (0x74, 42),
        };
        if op != v
            || self.data.len() != want
            || self.image.get(self.offset..self.offset + want) != Some(self.data.as_slice())
        {
            self.pmic.reg[0xb1] = 0xf4;
            return;
        }
        if v == 0x77 {
            self.pmic.reg[0xb3..=0xb4].copy_from_slice(&self.cfg.crc.to_le_bytes());
        }
        if v == 0x74 {
            self.granted = self.fault != Some(Injection::Invalid);
            self.fg.reg[0x6f] = if self.granted { 3 } else { 1 };
        }
        self.offset += want;
        self.data.clear();
        self.pmic.reg[0xb1] = 0;
    }
    fn reset(&mut self) {
        self.armed = false;
        self.resets += 1;
        self.fg.reg[0xe0] |= 2;
        self.fg.reg[0] |= 2;
        self.fg.reg[0x40] = if self.fault == Some(Injection::Boot) {
            0
        } else {
            0x82
        };
        if self.granted && self.fault != Some(Injection::Old) {
            self.pmic.reg[0x63] = 9;
        }
    }
}
/// Clones observe the same device, as do all four bus targets.
#[derive(Clone)]
pub struct Model(Rc<RefCell<State>>);
impl Model {
    /// Create a device on revision 3.8.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut chg = Bytes::charger();
        chg.reg[0xb7] = cfg.input;
        let mut fg = Words::gauge(false);
        fg.reg[0x19] = cfg.voltage;
        Self(Rc::new(RefCell::new(State {
            cfg,
            image: cfg.image(),
            fault: None,
            pmic: Bytes::main(crate::ModelConfig::default()),
            chg,
            fg,
            vi: Monitor::default(),
            data: vec![],
            offset: 0,
            armed: false,
            granted: false,
            resets: 0,
            commands: vec![],
            pages: vec![],
        })))
    }
    /// Active device parameters.
    pub fn config(&self) -> ModelConfig {
        self.0.borrow().cfg
    }
    /// Change an externally visible fault.
    pub fn inject(&self, fault: Option<Injection>) {
        let mut s = self.0.borrow_mut();
        if s.fault == Some(Injection::Boot) && fault.is_none() {
            s.fg.reg[0x40] = 0x82;
        }
        s.fault = fault;
    }
    /// Observed USR locks.
    pub fn locked(&self) -> bool {
        self.0.borrow().fg.reg[0xff] & 0x0e == 0x0e
    }
    /// Charger mode.
    pub fn mode(&self) -> u8 {
        self.0.borrow().chg.reg[0xbc]
    }
    /// Hardware resets.
    pub fn resets(&self) -> usize {
        self.0.borrow().resets
    }
    /// VIMON page selection log.
    pub fn pages(&self) -> Vec<u16> {
        self.0.borrow().pages.clone()
    }
    /// Session opcodes, including reset acknowledgements.
    pub fn commands(&self) -> Vec<u8> {
        self.0.borrow().commands.clone()
    }
    /// Attach to any adapter. Use the adapter's fault controls for removal.
    pub fn bus(&self) -> TargetBus {
        TargetBus::new()
            .with(PMIC.addr, Indexed::new(Primary(self.clone())))
            .with(CHG, Indexed::new(Power(self.clone())))
            .with(FG, Indexed::new(Gauge(self.clone())))
            .with(VI, Indexed::new(Window(self.clone())))
    }
}
struct Primary(Model);
struct Power(Model);
struct Gauge(Model);
struct Window(Model);
impl Registers<1> for Primary {
    fn read(&mut self, r: u8) -> [u8; 1] {
        self.0.0.borrow_mut().pmic.read(r)
    }
    fn write(&mut self, r: u8, b: [u8; 1]) -> bool {
        let mut s = self.0.0.borrow_mut();
        if !s.ack(PMIC.addr, r) {
            return false;
        }
        if r == 0x89 {
            s.opcode(b[0]);
        }
        if r == 0xbf && b == [15] {
            s.reset();
        }
        s.pmic.write(r, b)
    }
}
impl Registers<1> for Power {
    fn read(&mut self, r: u8) -> [u8; 1] {
        self.0.0.borrow_mut().chg.read(r)
    }
    fn write(&mut self, r: u8, b: [u8; 1]) -> bool {
        let mut s = self.0.0.borrow_mut();
        s.ack(CHG, r) && s.chg.write(r, b)
    }
}
impl Registers<2> for Gauge {
    fn read(&mut self, r: u8) -> [u8; 2] {
        self.0.0.borrow_mut().fg.read(r)
    }
    fn write(&mut self, r: u8, b: [u8; 2]) -> bool {
        let mut s = self.0.0.borrow_mut();
        if !s.ack(FG, r) || s.fault == Some(Injection::Lock) && r == 0xff && b[0] & 0x0e != 0 {
            return false;
        }
        if !s.fg.write(r, b) {
            return false;
        }
        if r == 0xe9 && b == [15, 8] {
            if !s.allowed() {
                return false;
            }
            s.armed = true;
            s.granted = false;
            if s.fault != Some(Injection::NoPor) {
                s.fg.reg[0xe0] |= 2;
            }
        }
        true
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        let mut s = self.0.0.borrow_mut();
        if s.fault != Some(Injection::Timer) {
            s.fg.reg[0x3f] = u16::MAX.wrapping_add((now.as_nanos() / 175_000_000) as u16);
        }
        None
    }
}
impl Registers<2> for Window {
    fn read(&mut self, r: u8) -> [u8; 2] {
        self.0.0.borrow_mut().vi.read(r)
    }
    fn write(&mut self, r: u8, b: [u8; 2]) -> bool {
        let mut s = self.0.0.borrow_mut();
        if !s.ack(VI, r) {
            return false;
        }
        if r == 0x70 {
            s.pages.push(u16::from_le_bytes(b));
        }
        if r < 128 {
            return s.vi.write(r, b);
        }
        let offset = usize::from(s.vi.page) * 256 + usize::from(r - 128) * 2;
        if !s.armed || !s.allowed() || offset != s.data.len() || offset >= 992 {
            return false;
        }
        s.data.extend_from_slice(&b);
        if s.offset == 8 && s.data.len() == 42 {
            s.pmic.reg[0xb1] = if s.data == s.image[8..50] { 0 } else { 0xf4 };
            s.offset = 50;
            s.data.clear();
        }
        true
    }
}
