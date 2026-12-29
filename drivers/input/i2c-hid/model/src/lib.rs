//! # halos-i2c-hid-model
//!
//! A HID-over-I2C device for tests, implementing [`i2c_model::Target`]
//! so it sits on any simulated bus ([`i2c_model::SimI2c`] directly,
//! or behind a controller model such as DesignWare's):
//!
//! * register-addressed reads per HID over I2C 1.0 §5–§7: a write of a
//!   2-byte register address followed by a repeated-START read returns
//!   the HID descriptor, the report descriptor, the input register or the
//!   data register's `GET_REPORT` answer; a plain read (no address) is the
//!   input register;
//! * writes to the command register executing `RESET`, `SET_POWER`,
//!   `GET_REPORT` (answered through the data register in the same
//!   transaction) and `SET_REPORT` (data through the data register), and
//!   to the output register (output reports);
//! * the reset handshake: after a `RESET` the device is busy for
//!   `ModelConfig::reset_latency`, then drops whatever input it had
//!   queued, queues the zero-length acknowledgement and asserts its
//!   interrupt line until the host reads it;
//! * an input queue the test fills ([`I2cHidModel::queue_input`]),
//!   reported length-prefixed with `ATTN` asserted while anything is
//!   pending and the device is powered on; a read with nothing pending
//!   answers length 0;
//! * `GET_REPORT`/`SET_REPORT` storage per report type and id, an output
//!   report log, the power state;
//! * faults ([`Fault`]): no interrupt or acknowledgement after reset, a
//!   bogus input length, a `0xffff` interrupt storm, a slow reset, NAKs
//!   on the address or on one opcode, a wrong `GET_REPORT` id, a bad
//!   descriptor version; and [`I2cHidModel::vanish`].
//!
//! The model encodes and decodes with `i2c_hid::wire` (the
//! descriptor layout, the command byte layout); what it *does* with them
//! is written here from the spec, independently of the driver.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hid::ReportType;
use hw::Instant;
use i2c_hid::wire::{Command, HidDesc, Opcode, PowerState};
use i2c_model::Target;
use sim::Presence;

/// Register addresses of the default device: the layout of the spec's
/// example (descriptor at 1, then report descriptor, input, output,
/// command, data).
pub mod regs {
    /// The HID descriptor register.
    pub const HID_DESC: u16 = 0x0001;
    /// `wReportDescRegister`.
    pub const REPORT_DESC: u16 = 0x0002;
    /// `wInputRegister`.
    pub const INPUT: u16 = 0x0003;
    /// `wOutputRegister`.
    pub const OUTPUT: u16 = 0x0004;
    /// `wCommandRegister`.
    pub const COMMAND: u16 = 0x0005;
    /// `wDataRegister`.
    pub const DATA: u16 = 0x0006;
}

/// A mouse (report id 1: three buttons, X, Y), a vendor feature report
/// with id `0x20` (four bytes; past the 4-bit id field, so its commands
/// use the escape byte) and an output report with id 3 (one byte).
pub const MOUSE_RDESC: &[u8] = &[
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05,
    0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x02,
    0x81, 0x06, 0xc0, 0xc0, 0x06, 0x00, 0xff, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x20, 0x15, 0x00, 0x26,
    0xff, 0x00, 0x75, 0x08, 0x95, 0x04, 0x09, 0x01, 0xb1, 0x02, 0x85, 0x03, 0x95, 0x01, 0x09, 0x02,
    0x91, 0x02, 0xc0,
];

/// What the device is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Where the HID descriptor is read (the driver's
    /// `Config::hid_desc_register` must match).
    pub hid_desc_register: u16,
    /// The HID descriptor it returns (`wReportDescLength` should match
    /// `report_desc`).
    pub desc: HidDesc,
    /// The report descriptor.
    pub report_desc: Vec<u8>,
    /// Do its reports start with a report id (the descriptor has
    /// `Report ID` items)? Decides how output-register writes are logged.
    pub numbered: bool,
    /// Time from `RESET` to the acknowledgement.
    pub reset_latency: Duration,
}

impl ModelConfig {
    /// A mouse ([`MOUSE_RDESC`]) with vendor/product `vendor:product`.
    #[must_use]
    pub fn mouse(vendor: u16, product: u16) -> Self {
        let mut desc = HidDesc::new(vendor, product);
        desc.report_desc_length = MOUSE_RDESC.len() as u16;
        desc.report_desc_register = regs::REPORT_DESC;
        desc.input_register = regs::INPUT;
        desc.max_input_length = 2 + 1 + 3;
        desc.output_register = regs::OUTPUT;
        desc.max_output_length = 2 + 1 + 1;
        desc.command_register = regs::COMMAND;
        desc.data_register = regs::DATA;
        desc.version_id = 0x0100;
        Self {
            hid_desc_register: regs::HID_DESC,
            desc,
            report_desc: MOUSE_RDESC.to_vec(),
            numbered: true,
            reset_latency: Duration::from_millis(5),
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::mouse(0x1234, 0x5678)
    }
}

/// A fault to inject. Faults stay until [`I2cHidModel::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// After `RESET`, neither assert the line nor queue the
    /// acknowledgement (what `I2C_HID_QUIRK_NO_IRQ_AFTER_RESET` devices do).
    NoIrqAfterReset,
    /// Input reads carry this length instead of the true one.
    BogusInputLength(u16),
    /// Assert the line with nothing queued and answer `0xffff` (what
    /// `I2C_HID_QUIRK_BOGUS_IRQ` devices do).
    BogusIrq,
    /// Take this long to reset instead of `reset_latency`.
    SlowReset(Duration),
    /// NAK the address of the next `n` transactions, then behave (a part
    /// asleep that wakes on the first clock edge).
    NakNext(u32),
    /// NAK the opcode byte of every command with this opcode.
    NakOpcode(Opcode),
    /// Answer `GET_REPORT` with another report id.
    WrongReportId,
    /// Report this `bcdVersion` in the HID descriptor.
    BadVersion(u16),
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// `RESET` commands executed.
    pub resets: u64,
    /// Resets completed (latency elapsed).
    pub resets_done: u64,
    /// `SET_POWER ON` commands.
    pub power_on: u64,
    /// `SET_POWER SLEEP` commands.
    pub power_sleep: u64,
    /// Input-register reads (latched frames).
    pub input_reads: u64,
    /// `GET_REPORT` commands answered.
    pub get_reports: u64,
    /// `SET_REPORT` commands stored.
    pub set_reports: u64,
    /// Writes whose length field or framing was wrong.
    pub protocol_errors: u64,
    /// Transactions NAKed.
    pub naks: u64,
}

/// What a read returns, latched at the (repeated) START.
#[derive(Debug, Clone, Default)]
struct Reading {
    bytes: Vec<u8>,
    at: usize,
}

/// A simulated HID-over-I2C device.
#[derive(Debug, Clone)]
pub struct I2cHidModel {
    cfg: ModelConfig,
    faults: Vec<Fault>,
    presence: Presence,
    now: Instant,
    power: PowerState,
    reset_done_at: Option<Instant>,
    reset_ack_pending: bool,
    queue: VecDeque<Vec<u8>>,
    reports: BTreeMap<(u8, u8), Vec<u8>>,
    outputs: Vec<(u8, Vec<u8>)>,
    wbuf: Vec<u8>,
    reading: Option<Reading>,
    stats: Stats,
}

impl I2cHidModel {
    /// A powered-on device that has not been reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            faults: Vec::new(),
            presence: Presence::new(0),
            now: Instant::ZERO,
            power: PowerState::On,
            reset_done_at: None,
            reset_ack_pending: false,
            queue: VecDeque::new(),
            reports: BTreeMap::new(),
            outputs: Vec::new(),
            wbuf: Vec::new(),
            reading: None,
            stats: Stats::default(),
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }

    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }

    /// Leave the bus: NAK every address from now on, drop the line.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Queue an input report (`report` is what follows the length field:
    /// the report id first if the device numbers its reports).
    pub fn queue_input(&mut self, report: &[u8]) {
        self.queue.push_back(report.to_vec());
    }

    /// Reports queued and not yet read.
    #[must_use]
    pub fn pending_inputs(&self) -> usize {
        self.queue.len()
    }

    /// Set what `GET_REPORT` of `ty`/`id` answers (`data` without the id).
    pub fn set_report_data(&mut self, ty: ReportType, id: u8, data: &[u8]) {
        self.reports.insert((ty as u8, id), data.to_vec());
    }

    /// What `SET_REPORT` last stored for `ty`/`id` (or what
    /// [`set_report_data`](Self::set_report_data) put there).
    #[must_use]
    pub fn report_data(&self, ty: ReportType, id: u8) -> Option<&[u8]> {
        self.reports.get(&(ty as u8, id)).map(Vec::as_slice)
    }

    /// Output reports written to the output register, as (id, data); id
    /// is 0 for an unnumbered device.
    #[must_use]
    pub fn outputs(&self) -> &[(u8, Vec<u8>)] {
        &self.outputs
    }

    /// The power state.
    #[must_use]
    pub fn power(&self) -> PowerState {
        self.power
    }

    /// Is a reset in progress?
    #[must_use]
    pub fn resetting(&self) -> bool {
        self.reset_done_at.is_some()
    }

    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }

    fn fault(&self, f: impl Fn(&Fault) -> bool) -> bool {
        self.faults.iter().any(f)
    }

    fn desc_bytes(&self) -> Vec<u8> {
        let mut d = self.cfg.desc;
        for f in &self.faults {
            if let Fault::BadVersion(v) = f {
                d.bcd_version = *v;
            }
        }
        d.encode().to_vec()
    }

    /// The input register's next frame; consumes what it reports.
    fn input_frame(&mut self) -> Vec<u8> {
        self.stats.input_reads += 1;
        if self.reset_ack_pending {
            self.reset_ack_pending = false;
            return vec![0, 0];
        }
        let Some(r) = self.queue.pop_front() else {
            if self.fault(|f| *f == Fault::BogusIrq) {
                return vec![0xff, 0xff];
            }
            return vec![0, 0];
        };
        let mut len = (2 + r.len()) as u16;
        for f in &self.faults {
            if let Fault::BogusInputLength(n) = f {
                len = *n;
            }
        }
        let mut out = len.to_le_bytes().to_vec();
        out.extend_from_slice(&r);
        out
    }

    fn le16(b: &[u8]) -> u16 {
        u16::from_le_bytes([b[0], b[1]])
    }

    /// A length-prefixed report as the data register returns it.
    fn framed(id: u8, data: &[u8]) -> Vec<u8> {
        let n = 2 + usize::from(id != 0) + data.len();
        let mut out = (n as u16).to_le_bytes().to_vec();
        if id != 0 {
            out.push(id);
        }
        out.extend_from_slice(data);
        out
    }

    /// The host addressed a register and now reads: what comes back.
    fn read_source(&mut self) -> Vec<u8> {
        let w = std::mem::take(&mut self.wbuf);
        if w.len() < 2 {
            return self.input_frame();
        }
        let reg = Self::le16(&w);
        let d = self.cfg.desc;
        if reg == self.cfg.hid_desc_register {
            self.desc_bytes()
        } else if reg == d.report_desc_register {
            self.cfg.report_desc.clone()
        } else if reg == d.input_register {
            self.input_frame()
        } else if reg == d.command_register {
            self.get_report(&w[2..])
        } else {
            Vec::new()
        }
    }

    /// `[GET_REPORT command][data register]` then a read.
    fn get_report(&mut self, rest: &[u8]) -> Vec<u8> {
        let Some((c, n)) = Command::decode(rest) else {
            self.stats.protocol_errors += 1;
            return Vec::new();
        };
        let data_reg = rest.get(n..n + 2).map(Self::le16);
        if c.opcode != Opcode::GET_REPORT || data_reg != Some(self.cfg.desc.data_register) {
            self.stats.protocol_errors += 1;
            return Vec::new();
        }
        self.stats.get_reports += 1;
        let data = self
            .reports
            .get(&(c.report_type, c.report_id))
            .cloned()
            .unwrap_or_default();
        let id = if self.fault(|f| *f == Fault::WrongReportId) && c.report_id != 0 {
            c.report_id.wrapping_add(1)
        } else {
            c.report_id
        };
        Self::framed(id, &data)
    }

    /// A write-only transaction ended: execute it.
    fn execute_write(&mut self) {
        let w = std::mem::take(&mut self.wbuf);
        if w.len() < 2 {
            return;
        }
        let reg = Self::le16(&w);
        let d = self.cfg.desc;
        if reg == d.command_register {
            self.command(&w[2..]);
        } else if reg == d.output_register {
            let Some(body) = self.length_framed(&w[2..]) else {
                return;
            };
            let (id, data) = match (self.cfg.numbered, body.split_first()) {
                (true, Some((id, rest))) => (*id, rest.to_vec()),
                _ => (0, body),
            };
            self.outputs.push((id, data));
        }
    }

    /// `[length][body]` with the length counting itself; `None` (and a
    /// protocol error) if it disagrees with what was written.
    fn length_framed(&mut self, b: &[u8]) -> Option<Vec<u8>> {
        if b.len() < 2 || usize::from(Self::le16(b)) != b.len() {
            self.stats.protocol_errors += 1;
            return None;
        }
        Some(b[2..].to_vec())
    }

    fn command(&mut self, rest: &[u8]) {
        let Some((c, n)) = Command::decode(rest) else {
            self.stats.protocol_errors += 1;
            return;
        };
        match c.opcode {
            Opcode::RESET => {
                self.stats.resets += 1;
                let lat = self
                    .faults
                    .iter()
                    .find_map(|f| match f {
                        Fault::SlowReset(d) => Some(*d),
                        _ => None,
                    })
                    .unwrap_or(self.cfg.reset_latency);
                self.queue.clear();
                self.reset_ack_pending = false;
                self.reset_done_at = Some(self.now + lat);
            }
            Opcode::SET_POWER => {
                if c.report_id & 3 == PowerState::Sleep as u8 {
                    self.stats.power_sleep += 1;
                    self.power = PowerState::Sleep;
                } else {
                    self.stats.power_on += 1;
                    self.power = PowerState::On;
                }
            }
            Opcode::SET_REPORT => {
                let tail = &rest[n..];
                if tail.len() < 2 || Self::le16(tail) != self.cfg.desc.data_register {
                    self.stats.protocol_errors += 1;
                    return;
                }
                let Some(body) = self.length_framed(&tail[2..]) else {
                    return;
                };
                let data = if c.report_id != 0 {
                    match body.split_first() {
                        Some((id, d)) if *id == c.report_id => d.to_vec(),
                        _ => {
                            self.stats.protocol_errors += 1;
                            return;
                        }
                    }
                } else {
                    body
                };
                self.stats.set_reports += 1;
                self.reports.insert((c.report_type, c.report_id), data);
            }
            _ => self.stats.protocol_errors += 1,
        }
    }

    /// Would the opcode byte just written be NAKed?
    fn nak_opcode(&self) -> bool {
        let w = &self.wbuf;
        if w.len() != 4 || Self::le16(w) != self.cfg.desc.command_register {
            return false;
        }
        let op = Opcode(w[3] & 0x0f);
        self.fault(|f| *f == Fault::NakOpcode(op))
    }
}

impl Target for I2cHidModel {
    fn start(&mut self, read: bool) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        if let Some(i) = self
            .faults
            .iter()
            .position(|f| matches!(f, Fault::NakNext(_)))
        {
            let Fault::NakNext(n) = self.faults[i] else {
                unreachable!()
            };
            if n <= 1 {
                self.faults.remove(i);
            } else {
                self.faults[i] = Fault::NakNext(n - 1);
            }
            if n > 0 {
                self.stats.naks += 1;
                self.wbuf.clear();
                return false;
            }
        }
        if read {
            let bytes = self.read_source();
            self.reading = Some(Reading { bytes, at: 0 });
        } else {
            // A new write: whatever an earlier unfinished write held is
            // abandoned (a repeated START in write direction).
            self.reading = None;
            self.wbuf.clear();
        }
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if !self.presence.is_present() {
            return false;
        }
        self.wbuf.push(byte);
        !self.nak_opcode()
    }

    fn read(&mut self) -> u8 {
        let Some(r) = self.reading.as_mut() else {
            return 0xff;
        };
        let b = r.bytes.get(r.at).copied().unwrap_or(0);
        r.at += 1;
        b
    }

    fn stop(&mut self) {
        if self.reading.take().is_none() && !self.nak_opcode() {
            self.execute_write();
        }
        self.wbuf.clear();
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.power == PowerState::On
            && (self.reset_ack_pending
                || !self.queue.is_empty()
                || self.fault(|f| *f == Fault::BogusIrq))
    }

    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        if let Some(t) = self.reset_done_at {
            if now >= t {
                self.reset_done_at = None;
                self.stats.resets_done += 1;
                self.queue.clear();
                if !self.fault(|f| *f == Fault::NoIrqAfterReset) {
                    self.reset_ack_pending = true;
                }
            } else {
                return Some(t);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use i2c::{Addr, Msg};
    use i2c_model::TargetBus;

    const A: Addr = Addr::new(0x2c);

    #[test]
    fn descriptor_and_input() {
        let mut bus = TargetBus::new().with(A, I2cHidModel::new(ModelConfig::default()));
        let mut d = [0u8; 30];
        bus.execute(&mut [Msg::write(A, &[1, 0]), Msg::read(A, &mut d)])
            .unwrap();
        let desc = HidDesc::decode(&d).unwrap();
        assert_eq!(desc.validate(), Ok(()));
        assert_eq!(desc.vendor_id, 0x1234);
        bus.target_mut::<I2cHidModel>(A)
            .unwrap()
            .queue_input(&[1, 2, 3, 4]);
        assert!(bus.irq_asserted(A));
        let mut f = [0u8; 6];
        bus.execute(&mut [Msg::read(A, &mut f)]).unwrap();
        assert_eq!(f, [6, 0, 1, 2, 3, 4]);
        assert!(!bus.irq_asserted(A));
        bus.execute(&mut [Msg::read(A, &mut f)]).unwrap();
        assert_eq!(f, [0; 6]);
    }

    #[test]
    fn reset_acks_after_latency() {
        let mut bus = TargetBus::new().with(A, I2cHidModel::new(ModelConfig::default()));
        bus.execute(&mut [Msg::write(A, &[5, 0, 0x00, 0x01])])
            .unwrap();
        assert!(bus.target::<I2cHidModel>(A).unwrap().resetting());
        assert_eq!(
            bus.tick(Instant::from_nanos(1)),
            Some(Instant::from_nanos(5_000_000))
        );
        assert!(!bus.irq_asserted(A));
        assert_eq!(bus.tick(Instant::from_nanos(5_000_000)), None);
        assert!(bus.irq_asserted(A));
    }
}
