//! GPIO-level SPMI target. Decode SDATA on falling clock edges,
//! checking arbitration, sequence start, frame parity and turnaround.
//! Peripherals implement [`spmi_model::Target`] on [`Model::bus`].
#![forbid(unsafe_code)]
pub mod fixture;
use gpio::{Direction, Gpio, Line};
use hw::Kind;
use spmi::{Data, Peripheral};
use spmi_bitbang::{Config, Timeouts};
use spmi_model::TargetBus;
use std::collections::VecDeque;

/// SPMI wires in the simulated GPIO adapter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// SCLK.
    Clock,
    /// SDATA.
    Data,
}
/// Physical line inversion in a simulated adapter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Invert SCLK.
    pub invert_clock: bool,
    /// Invert SDATA.
    pub invert_data: bool,
}
impl ModelConfig {
    fn line(self, pin: Pin) -> Line<Pin> {
        let active_low = match pin {
            Pin::Clock => self.invert_clock,
            Pin::Data => self.invert_data,
        };
        Line { pin, active_low }
    }
    /// Driver-side line assignment.
    pub fn adapter(self) -> Config<Pin> {
        Config {
            clock: self.line(Pin::Clock),
            data: self.line(Pin::Data),
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Injection at a target frame or GPIO operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reject the next write.
    Nack,
    /// Flip a parity bit on the next read.
    Parity(usize),
    /// Fail all operations on one pad until cleared.
    Pad(Option<Pin>),
}
/// Observed host transaction, including writes rejected by the target.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Transaction {
    /// Addressed peripheral.
    pub page: Peripheral,
    /// Low register byte.
    pub offset: u8,
    /// Command byte.
    pub opcode: u8,
    /// Bytes sampled or returned.
    pub bytes: Vec<u8>,
    /// Target accepted the request.
    pub accepted: bool,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Step {
    #[default]
    Idle,
    Arbitration(usize),
    Start(u8),
    Command,
    Payload,
    Park,
    Reply,
    End,
    Done,
    Broken,
}

struct Request {
    sid: u8,
    opcode: u8,
    read: bool,
    n: usize,
    address: usize,
    input: Vec<u8>,
}
impl Request {
    fn parse(command: u16) -> Option<Self> {
        let opcode = command as u8;
        let (read, mask, address) = match opcode {
            0x00..=0x0f => (false, 15, 1),
            0x20..=0x2f => (true, 15, 1),
            0x30..=0x37 => (false, 7, 2),
            0x38..=0x3f => (true, 7, 2),
            0x40..=0x5f => (false, 0, 0),
            0x60..=0x7f => (true, 0, 0),
            _ => return None,
        };
        Some(Self {
            sid: (command >> 8) as u8,
            opcode,
            read,
            n: 1 + usize::from(opcode & mask),
            address,
            input: Vec::new(),
        })
    }
    fn next(&self) -> Step {
        let left = self.address + if self.read { 0 } else { self.n };
        if self.input.len() == left {
            Step::Park
        } else {
            Step::Payload
        }
    }
    fn transaction(self) -> Transaction {
        let page = if self.address == 2 { self.input[0] } else { 0 };
        let offset = match self.address {
            0 => self.opcode & 31,
            n => self.input[n - 1],
        };
        let bytes = if self.read {
            vec![0; self.n]
        } else {
            self.input[self.address..].to_vec()
        };
        Transaction {
            page: Peripheral::new(self.sid, page).unwrap(),
            offset,
            opcode: self.opcode,
            bytes,
            accepted: false,
        }
    }
}

/// A line-level target and its attached peripheral bank.
#[derive(Default)]
pub struct Model {
    cfg: ModelConfig,
    /// Attached pages. Extended commands longer than eight bytes are
    /// dispatched as two contiguous accesses at this boundary.
    pub bus: TargetBus,
    /// Completed command history.
    pub history: Vec<Transaction>,
    /// SDATA as driven by the host on each falling edge, after inversion.
    pub levels: Vec<Option<bool>>,
    /// Sequence or host parity errors.
    pub errors: usize,
    /// Host released SCLK before finishing.
    pub aborted: usize,
    step: Step,
    clock: Option<bool>,
    data: Option<bool>,
    sample: bool,
    frame: u16,
    bits: u8,
    request: Option<Request>,
    reply: VecDeque<bool>,
    nack: bool,
    parity: Option<usize>,
    failed: Option<Pin>,
    gone: bool,
}
impl Model {
    /// Build an adapter with the specified line inversion.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            ..Self::default()
        }
    }
    /// Original adapter configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject a target or pad fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Nack => self.nack = true,
            Fault::Parity(i) => self.parity = Some(i),
            Fault::Pad(p) => self.failed = p,
        }
    }
    /// Simulate removal of the GPIO adapter.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    /// Both pads released by the master.
    pub const fn released(&self) -> bool {
        self.clock.is_none() && self.data.is_none()
    }
    fn check(&self, pin: Pin) -> Result<(), Kind> {
        if self.gone {
            Err(Kind::Gone)
        } else if self.failed == Some(pin) {
            Err(Kind::Device)
        } else {
            Ok(())
        }
    }
    fn bad(&mut self) {
        self.step = Step::Broken;
        self.errors += 1;
    }
    fn frame(&mut self, command: bool) {
        let Some(v) = self.data else {
            self.bad();
            return;
        };
        self.frame = (self.frame << 1) | u16::from(v);
        self.bits += 1;
        if self.bits != if command { 13 } else { 9 } {
            return;
        }
        let payload = self.frame >> 1;
        if self.frame.count_ones() & 1 == 0 {
            self.bad();
            return;
        }
        self.bits = 0;
        self.frame = 0;
        if command {
            self.request = Request::parse(payload);
        } else if let Some(r) = &mut self.request {
            r.input.push(payload as u8);
        }
        if let Some(r) = &self.request {
            self.step = r.next();
        } else {
            self.bad();
        }
    }
    fn perform(&mut self, tx: &mut Transaction, read: bool) -> bool {
        if !read && core::mem::take(&mut self.nack) {
            return false;
        }
        if usize::from(tx.offset) + tx.bytes.len() > 256 {
            return false;
        }
        for (i, b) in tx.bytes.chunks_mut(8).enumerate() {
            let d = if read { Data::Read(b) } else { Data::Write(b) };
            if self
                .bus
                .execute(tx.page, tx.offset + (i * 8) as u8, d)
                .is_err()
            {
                return false;
            }
        }
        true
    }
    fn respond(&mut self) {
        let Some(r) = self.request.take() else {
            self.bad();
            return;
        };
        let read = r.read;
        let mut tx = r.transaction();
        tx.accepted = self.perform(&mut tx, read);
        if read {
            let fault = self.parity.take();
            for (i, &byte) in tx.bytes.iter().enumerate() {
                for j in (0..8).rev() {
                    self.reply.push_back(tx.accepted && byte & (1 << j) != 0);
                }
                let parity = byte.count_ones() & 1 == 0;
                self.reply
                    .push_back(tx.accepted && (parity ^ (fault == Some(i))));
            }
        } else {
            self.reply.push_back(tx.accepted);
        }
        self.history.push(tx);
        self.step = Step::Reply;
    }
    fn fall(&mut self) {
        self.levels.push(self.data);
        match self.step {
            Step::Arbitration(i) => {
                let expected = match i {
                    0 | 2 | 8 => Some(true),
                    1 => Some(false),
                    _ => None,
                };
                if self.data != expected {
                    self.bad();
                } else if i == 8 {
                    self.step = Step::Start(0);
                } else {
                    self.step = Step::Arbitration(i + 1);
                }
            }
            Step::Command => self.frame(true),
            Step::Payload => self.frame(false),
            Step::Park if self.data.is_none() => self.respond(),
            Step::Reply if self.data.is_none() => {
                if self.reply.is_empty() {
                    self.step = Step::End;
                }
            }
            Step::End if self.data.is_none() => self.step = Step::Done,
            Step::Broken => {}
            _ => self.bad(),
        }
    }
    fn clock(&mut self, level: Option<bool>) {
        let old = self.clock;
        self.clock = level;
        match (old, level) {
            (_, None) => {
                if !matches!(self.step, Step::Idle | Step::Done) {
                    self.aborted += 1;
                }
                self.request = None;
                self.frame = 0;
                self.bits = 0;
                self.reply.clear();
                self.sample = false;
                self.step = Step::Idle;
            }
            (None, Some(false)) => self.step = Step::Arbitration(0),
            (None, Some(true)) => self.bad(),
            (Some(true), Some(false)) => self.fall(),
            (Some(false), Some(true)) if self.step == Step::Reply => {
                self.sample = self.reply.pop_front().unwrap_or(false);
            }
            _ => {}
        }
    }
    fn data(&mut self, level: Option<bool>) {
        self.data = level;
        if let Step::Start(n) = self.step {
            if self.clock != Some(false) || level != Some(n == 1) {
                self.bad();
            } else if n == 2 {
                self.step = Step::Command;
            } else {
                self.step = Step::Start(n + 1);
            }
        }
    }
}
impl Gpio for Model {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, p: Pin) -> Result<bool, Kind> {
        self.check(p)?;
        let high = match p {
            Pin::Clock => self.clock.unwrap_or(false),
            Pin::Data => self.data.unwrap_or(self.sample),
        };
        Ok(self.cfg.line(p).invert_if_needed(high))
    }
    fn set(&mut self, p: Pin, high: bool) -> Result<(), Kind> {
        self.check(p)?;
        if match p {
            Pin::Clock => self.clock.is_none(),
            Pin::Data => self.data.is_none(),
        } {
            return Err(Kind::Invalid);
        }
        self.set_direction(p, Some(high))
    }
}
impl Direction for Model {
    fn set_direction(&mut self, p: Pin, level: Option<bool>) -> Result<(), Kind> {
        self.check(p)?;
        let logical = level.map(|v| self.cfg.line(p).invert_if_needed(v));
        match p {
            Pin::Clock => self.clock(logical),
            Pin::Data => self.data(logical),
        }
        Ok(())
    }
}
