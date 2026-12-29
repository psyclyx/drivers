//! Bluetooth UART peer. Independently decodes serial framing, vendor
//! commands, streamed EDL policy and power pulses. Standard HCI commands
//! and ACL traffic go through [`bt_hci_model::HciController`].
//! The WCN786x part follows what the stock host library sends and accepts.
//! No radio was observed.
#![forbid(unsafe_code)]
use bt_hci::{BdAddr, Opcode, PacketType};
use bt_hci_model::HciController;
use core::time::Duration;
use gpio::Gpio;
use hw::{Diag, Kind, Sleep};
use std::collections::VecDeque;
use uart::{Flow, Line, Uart};
use uart_model::Peer;

/// Simulated H:4 chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Profile {
    /// Standard dual mode radio.
    Plain,
    /// HCD patch loader.
    Broadcom,
    /// WCN3990 UART and IBS.
    Qualcomm,
    /// WCN7850 family UART and IBS, answering in command completions.
    Wcn,
    /// WCN786x: the same behind a peripheral core that starts Bluetooth.
    Peach,
}
/// Initial controller and line assumptions.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Vendor interface.
    pub profile: Profile,
    /// Maximum bytes per FIFO operation.
    pub width: usize,
    /// Configuration of the HCI core.
    pub hci: bt_hci_model::ModelConfig,
    /// SoC ID of a [`Profile::Wcn`] or [`Profile::Peach`] radio.
    pub soc: u32,
    /// Board ID its patched firmware reports.
    pub board: u16,
    /// Firmware state of a [`Profile::Peach`] radio's peripheral and
    /// security core at power-on: 0 without, 0x0b while UWB loads it, 0x17
    /// loaded, 5 or 6 not wanted.
    pub loads: [u8; 2],
}
impl ModelConfig {
    /// Synthetic dual-mode target with zero command latency.
    #[must_use]
    pub fn new(profile: Profile) -> Self {
        let mut hci = bt_hci_model::ModelConfig::dual_mode();
        hci.cmd_latency = Duration::ZERO;
        hci.nocp_latency = Duration::ZERO;
        hci.page_time = Duration::ZERO;
        Self {
            profile,
            width: 16,
            hci,
            soc: if profile == Profile::Peach {
                0x4021_0200
            } else {
                0x4017_0200
            },
            board: 0,
            loads: [0; 2],
        }
    }
}
/// One-shot peer faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Omit a reply.
    Drop(Opcode),
    /// Fail a command with this status.
    Reject(Opcode, u8),
    /// Corrupt the next vendor event or EDL answer.
    BadVendor,
    /// Ignore a number of in-band wake indications.
    IgnoreWake(u8),
    /// Ignore the requested address write.
    IgnoreAddress,
    /// A WCN7850 family radio acknowledges every segment, also those the
    /// patch says to stream. Stays set.
    Acknowledge,
    /// The next core that starts its firmware reports this status.
    Boot(u8),
    /// Answer the peripheral core's request with this code by this status.
    Refuse(u8, u8),
    /// Ignore the peripheral core's request with this code.
    Ignore(u8),
    /// Send a wake byte before the answer to this request.
    Stir(u8),
}

fn uart_rate(code: u8) -> Option<u32> {
    let rates = [
        115_200, 57_600, 38_400, 19_200, 9600, 230_400, 250_000, 460_800, 500_000, 720_000,
        921_600, 1_000_000, 1_250_000, 2_000_000, 3_000_000, 4_000_000, 1_600_000, 3_200_000,
    ];
    rates.get(usize::from(code)).copied()
}

/// End of an ELF file by its program table.
fn elf_end(b: &[u8]) -> Option<usize> {
    let word = |at: usize| Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?) as usize);
    let half = |at: usize| {
        Some(usize::from(u16::from_le_bytes([
            *b.get(at)?,
            *b.get(at + 1)?,
        ])))
    };
    let (table, sizes, offset, size) = match b.get(4)? {
        1 => (word(28)?, 42, 4, 16),
        _ => (word(32)?, 54, 8, 32),
    };
    let (entry, count) = (half(sizes)?, half(sizes + 2)?);
    let mut end = table + entry * count;
    for i in 0..count {
        let at = table + i * entry;
        end = end.max(word(at + offset)? + word(at + size)?);
    }
    Some(end)
}

/// The controller side, also usable with other UART models.
pub struct Radio {
    cfg: ModelConfig,
    fault: Option<Fault>,
    armed: Option<(u8, Fault)>,
    raw: Vec<u8>,
    staged: Vec<u8>,
    time: u64,
    wait_baud: Option<u32>,
    /// Standard command and ACL model.
    pub hci: HciController,
    /// All commands in order, with the HCI header.
    pub commands: Vec<Vec<u8>>,
    /// All complete data frames.
    pub data: Vec<(PacketType, Vec<u8>)>,
    /// Successfully transferred patch and NVM TLVs.
    pub images: Vec<Vec<u8>>,
    /// Host in-band control bytes.
    pub controls: Vec<u8>,
    /// Radio power pulses on UART TX.
    pub pulses: Vec<(u32, u8)>,
    /// Current controller baud.
    pub baud: u32,
    /// Electrical or framing mismatches detected.
    pub errors: usize,
    /// Current PCM parameters.
    pub pcm: [u8; 5],
    /// Most recently programmed sleep parameters.
    pub sleep: Option<[u8; 12]>,
    /// Whether a WCN7850 family radio sends its log.
    pub logging: bool,
    /// A WCN7850 family radio was told that its power goes.
    pub shutdown: bool,
    /// WCN786x requests to the peripheral core in order, from the opcode.
    pub requests: Vec<Vec<u8>>,
    /// WCN786x files by core number.
    pub shared: Vec<(u8, Vec<u8>)>,
    /// WCN786x firmware states, as [`ModelConfig::loads`].
    pub loads: [u8; 2],
    /// Whether Bluetooth answers. The peripheral core of a WCN786x starts
    /// and stops it.
    pub active: bool,
    held: Vec<u8>,
    /// Whether a WCN3990 power pulse has asserted the radio.
    pub powered: bool,
}
impl Radio {
    /// Prepowered synthetic controller.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            hci: HciController::new(cfg.hci.clone()),
            requests: Vec::new(),
            shared: Vec::new(),
            loads: cfg.loads,
            active: cfg.profile != Profile::Peach,
            held: Vec::new(),
            cfg,
            fault: None,
            armed: None,
            raw: Vec::new(),
            staged: Vec::new(),
            time: 0,
            wait_baud: None,
            commands: Vec::new(),
            data: Vec::new(),
            images: Vec::new(),
            controls: Vec::new(),
            pulses: Vec::new(),
            baud: 115_200,
            errors: 0,
            pcm: [0; 5],
            sleep: None,
            logging: true,
            shutdown: false,
            powered: true,
        }
    }
    /// Initial configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Set a one-shot peer error.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Remove and restore power. The records stay, the RAM does not.
    pub fn power_cycle(&mut self) {
        self.raw.clear();
        self.staged.clear();
        self.images.clear();
        self.wait_baud = None;
        self.baud = 115_200;
        self.logging = true;
        self.shutdown = false;
        self.shared.clear();
        self.held.clear();
        self.loads = self.cfg.loads;
        self.active = self.cfg.profile != Profile::Peach;
    }
    /// Raise a one-shot error at the next EDL request with this code.
    pub const fn on_request(&mut self, request: u8, f: Fault) {
        self.armed = Some((request, f));
    }
    /// Move the HCI controller clock and deliver any newly due events.
    pub fn advance(&mut self, now_ns: u64, out: &mut VecDeque<u8>) {
        self.time = self.time.max(now_ns);
        while let Some(packet) = self.hci.pop_due(self.time) {
            out.push_back(packet.kind as u8);
            out.extend(packet.bytes);
        }
    }
    fn complete(out: &mut VecDeque<u8>, op: Opcode, status: u8, extra: &[u8]) {
        let [a, b] = op.0.to_le_bytes();
        out.extend([4, 0x0e, 4 + extra.len() as u8, 1, a, b, status]);
        out.extend(extra);
    }
    fn vendor(&mut self, out: &mut VecDeque<u8>, body: &[u8]) {
        if self.fault == Some(Fault::BadVendor) {
            self.fault = None;
            out.extend([4, 255, 1, 0xfe]);
        } else {
            out.extend([4, 255, body.len() as u8]);
            out.extend(body);
        }
    }
    fn address(&mut self, bytes: [u8; 6]) {
        if self.fault == Some(Fault::IgnoreAddress) {
            self.fault = None;
        } else {
            self.hci.config_mut().bdaddr = BdAddr(bytes);
        }
    }
    fn broadcom(&mut self, out: &mut VecDeque<u8>, op: Opcode, params: &[u8]) {
        match (op.0, params) {
            (0xfc79, []) => Self::complete(out, op, 0, &[7, 0, 0, 0, 0, 0]),
            (0xfc6e, []) => Self::complete(out, op, 0, &[0x49, 2, 3, 4, 5, 6, 7, 8]),
            (0xfc1d, []) => Self::complete(out, op, 0, &self.pcm),
            (0xfc1c, p) if p.len() == 5 => {
                self.pcm.copy_from_slice(p);
                Self::complete(out, op, 0, &[]);
            }
            (0xfc27, p) if p.len() == 12 => {
                self.sleep = p.try_into().ok();
                Self::complete(out, op, 0, &[]);
            }
            (0xfc18, [0, 0, a, b, c, d]) => {
                self.baud = u32::from_le_bytes([*a, *b, *c, *d]);
                Self::complete(out, op, 0, &[]);
            }
            (0xfc01, addr) if addr.len() == 6 => {
                self.address(addr.try_into().unwrap());
                Self::complete(out, op, 0, &[]);
            }
            (0xfc4e, _) => {
                self.hci.config_mut().hci_rev = 0x42;
                Self::complete(out, op, 0, &[]);
            }
            _ => Self::complete(out, op, 0, &[]),
        }
    }
    /// Accept a segment. Some if it was sound, with whether it was the
    /// last and the image's event mode.
    fn collect(&mut self, data: &[u8]) -> Option<(bool, u8)> {
        self.staged.extend(data);
        let bytes = &self.staged;
        if bytes.len() < 4 {
            self.errors += 1;
            return None;
        }
        let elf = bytes.starts_with(b"\x7fELF") && self.cfg.profile == Profile::Peach;
        let total = if elf {
            elf_end(bytes).unwrap_or(0)
        } else {
            4 + usize::from(bytes[1]) + (usize::from(bytes[2]) << 8) + (usize::from(bytes[3]) << 16)
        };
        let mode = if elf {
            3
        } else if bytes[0] == 1 {
            bytes.get(14).copied().unwrap_or(0)
        } else {
            0
        };
        if bytes.len() > total || data.len() > 243 || (bytes.len() < total && data.len() != 243) {
            self.errors += 1;
            return None;
        }
        let last = bytes.len() == total;
        if last {
            self.images.push(core::mem::take(&mut self.staged));
        }
        Some((last, mode))
    }
    fn segment(&mut self, out: &mut VecDeque<u8>, data: &[u8]) {
        let Some((last, mode)) = self.collect(data) else {
            self.vendor(out, &[0, 4, 2]);
            return;
        };
        if mode & 1 == 0 || last {
            self.vendor(out, &[0, 4, 0]);
        }
        if mode & 2 == 0 {
            Self::complete(out, Opcode(0xfc00), 0, &[]);
        }
    }
    fn qca(&mut self, out: &mut VecDeque<u8>, line: Line, op: Opcode, params: &[u8]) {
        match (op.0, params) {
            (0xfc00, [0x19]) => {
                self.vendor(
                    out,
                    &[0, 2, 0x34, 0x12, 0, 0, 1, 0, 1, 2, 0x10, 0x20, 0x30, 0x40],
                );
                Self::complete(out, op, 0, &[]);
            }
            (0xfc00, [0x1e, n, data @ ..]) if data.len() == usize::from(*n) => {
                self.segment(out, data);
            }
            (0xfc14, addr) if addr.len() == 6 => {
                let mut address: [u8; 6] = addr.try_into().unwrap();
                address.reverse();
                self.address(address);
                Self::complete(out, op, 0, &[]);
            }
            (0xfc48, [code]) if line.flow == Flow::Hold => {
                if let Some(baud) = uart_rate(*code) {
                    self.wait_baud = Some(baud);
                    self.baud = baud;
                } else {
                    self.errors += 1;
                }
            }
            _ => Self::complete(out, op, 1, &[]),
        }
    }
    /// Completion of an EDL request, with the request echoed.
    fn edl(&mut self, out: &mut VecDeque<u8>, request: u8, data: &[u8]) {
        let op = Opcode(0xfc00);
        if self.fault == Some(Fault::BadVendor) {
            self.fault = None;
            Self::complete(out, op, 0, &[]);
        } else {
            Self::complete(out, op, 0, &[&[request], data].concat());
        }
    }
    fn wcn(&mut self, out: &mut VecDeque<u8>, line: Line, op: Opcode, params: &[u8]) {
        // Which steps need a patch, an NVM and a reset in between.
        let patched = !self.images.is_empty();
        let peach = self.cfg.profile == Profile::Peach;
        match (op.0, params) {
            (0xfc00, [0x19]) => {
                let product = if peach { 0x1e } else { 0x34 };
                let mut version = vec![0x0c, product, 0x12, 0, 0, 1, 0, 0, 2];
                version.extend(self.cfg.soc.to_le_bytes());
                self.edl(out, 0x19, &version);
            }
            (0xfc00, [0x1e, n, data @ ..]) if data.len() == usize::from(*n) => {
                match self.collect(data) {
                    Some((last, mode))
                        if last || mode & 1 == 0 || self.fault == Some(Fault::Acknowledge) =>
                    {
                        self.edl(out, 0x1e, &[]);
                    }
                    Some(_) => {}
                    None => Self::complete(out, op, 2, &[]),
                }
            }
            (0xfc00, [0x20]) => self.edl(out, 0x20, b"\x0bMODEL.2.0-1"),
            (0xfc00, [0x23]) if patched => {
                let [high, low] = self.cfg.board.to_be_bytes();
                self.edl(out, 0x23, &[if peach { 2 } else { 3 }, high, low]);
            }
            (0xfc08, []) => {
                self.shutdown = true;
                Self::complete(out, op, 0, &[]);
            }
            (0xfc14, addr) if addr.len() == 6 => {
                let mut address: [u8; 6] = addr.try_into().unwrap();
                address.reverse();
                self.address(address);
                Self::complete(out, op, 0, &[]);
            }
            (0xfc17, [0x14, on]) => {
                self.logging = *on != 0;
                Self::complete(out, op, 0, &[]);
            }
            (0xfc48, [code]) if peach => {
                self.change(*code, &[4, 0x0e, 4, 1, 0x48, 0xfc, 1]);
            }
            (0xfc48, [code]) => match uart_rate(*code) {
                Some(baud) if line.flow == Flow::Hold => {
                    self.wait_baud = Some(baud);
                    self.baud = baud;
                }
                // Nothing holds the answer back. The host receives it at
                // the wrong speed.
                Some(baud) if line.flow == Flow::Ready => {
                    self.baud = baud;
                    out.extend([0x00, 0xa5, 0xfd, 0x04, 0xff]);
                }
                _ => self.errors += 1,
            },
            _ => Self::complete(out, op, 1, &[]),
        }
    }
    /// Go to another speed and answer once the host has followed.
    fn change(&mut self, code: u8, answer: &[u8]) {
        match uart_rate(code) {
            Some(baud) => {
                self.baud = baud;
                self.held = answer.to_vec();
            }
            None => self.errors += 1,
        }
    }
    fn core_event(out: &mut VecDeque<u8>, body: &[u8]) {
        out.extend([0x34, 0, 0xff, body.len() as u8 + 1, 0xf0]);
        out.extend(body);
    }
    /// Report the firmware start of the peripheral or the security core.
    fn booted(&mut self, out: &mut VecDeque<u8>, core: usize) {
        let mut status = 0;
        if let Some(Fault::Boot(code)) = self.fault {
            (self.fault, status) = (None, code);
        } else {
            self.loads[core] = 0x17;
        }
        Self::core_event(out, &[3, status, [0, 3][core]]);
    }
    fn request(&mut self, data: &[u8], out: &mut VecDeque<u8>) {
        self.requests.push(data.to_vec());
        let (op, code, params) = ([data[0], data[1]], data[3], &data[4..]);
        let done = |out: &mut VecDeque<u8>, status: u8, extra: &[u8]| {
            let head = [1, 1, op[0], op[1], status, code];
            Self::core_event(out, &[&head[..], extra].concat());
        };
        match self.fault {
            Some(Fault::Refuse(target, status)) if target == code => {
                self.fault = None;
                if code == 0 {
                    Self::core_event(out, &[0, status, 1, op[0], op[1]]);
                } else {
                    done(out, status, params);
                }
                return;
            }
            Some(Fault::Ignore(target)) if target == code => {
                self.fault = None;
                return;
            }
            Some(Fault::Stir(target)) if target == code => {
                self.fault = None;
                out.push_back(0xfd);
            }
            _ => {}
        }
        let slot = |ss: u8| usize::from(ss == 3);
        match (op, code, params) {
            ([0xf0, 0xff], 5, [ss @ (0 | 3)]) => {
                let mut extra = vec![*ss, 0x1e, 0, 0, 0, 5, 0, 0, 2];
                extra.extend(self.cfg.soc.to_le_bytes());
                extra.push(1);
                done(out, 0, &extra);
            }
            ([0xf0, 0xff], 6, [ss @ (0 | 3), n, data @ ..])
                if data.len() == usize::from(*n) && self.loads[slot(*ss)] == 0 =>
            {
                let before = self.images.len();
                match self.collect(data) {
                    Some((last, mode)) => {
                        if last || mode & 1 == 0 || self.fault == Some(Fault::Acknowledge) {
                            done(out, 0, &[*ss]);
                        }
                    }
                    None => done(out, 2, &[*ss]),
                }
                if self.images.len() != before {
                    self.shared.push((*ss, self.images.pop().unwrap()));
                    if *ss == 3 {
                        self.booted(out, 1);
                    }
                }
            }
            ([0xf0, 0xff], 8, [ss @ (0 | 3), 0]) => {
                let slot = slot(*ss);
                done(out, self.loads[slot], &[*ss]);
                if self.loads[slot] == 0x0b {
                    self.booted(out, slot);
                }
            }
            ([0xf0, 0xff], 9, [ss]) => {
                done(out, 0, &[&[*ss, 10][..], b"PERI.2.0-1"].concat());
            }
            ([0xf0, 0xff], 0x0a, []) if self.shared.len() == 1 => {
                let [high, low] = self.cfg.board.to_be_bytes();
                done(out, 0, &[2, high, low]);
            }
            ([0xf1, 0xff], 0, [1, on @ 0..=1]) => {
                // Bluetooth starts only when the cores before it run.
                let ready = self.loads[0] == 0x17 && matches!(self.loads[1], 0x17 | 5 | 6);
                Self::core_event(out, &[0, u8::from(!ready), 1, op[0], op[1]]);
                if ready {
                    self.active = *on == 1;
                    Self::core_event(out, &[2, 1, *on]);
                }
            }
            ([0xf1, 0xff], 2, [speed]) => {
                self.change(*speed, &[0x34, 0, 0xff, 7, 0xf0, 1, 1, 0xf1, 0xff, 1, 2]);
            }
            ([0xf1, 0xff], 3, []) if self.shared.len() == 2 => {
                done(out, 0, &[]);
                self.booted(out, 0);
            }
            _ => {
                self.errors += 1;
                done(out, 1, &[]);
            }
        }
    }
    fn command(&mut self, line: Line, data: &[u8], out: &mut VecDeque<u8>) {
        self.commands.push(data.to_vec());
        if !self.active {
            self.errors += 1;
            return;
        }
        let op = Opcode(u16::from_le_bytes([data[0], data[1]]));
        if op.0 == 0xfc00
            && let Some((request, fault)) = self.armed
            && data.get(3) == Some(&request)
        {
            self.armed = None;
            self.fault = Some(fault);
        }
        if self.fault == Some(Fault::Drop(op)) {
            self.fault = None;
            return;
        }
        if let Some(Fault::Reject(target, status)) = self.fault
            && op == target
        {
            self.fault = None;
            Self::complete(out, op, status, &[]);
            return;
        }
        if op.0 < 0xfc00 {
            self.hci.command(data, self.time);
            self.advance(self.time, out);
            return;
        }
        match self.cfg.profile {
            Profile::Broadcom => self.broadcom(out, op, &data[3..]),
            Profile::Qualcomm => self.qca(out, line, op, &data[3..]),
            Profile::Wcn | Profile::Peach => self.wcn(out, line, op, &data[3..]),
            Profile::Plain => Self::complete(out, op, 1, &[]),
        }
    }
    fn control(&mut self, line: Line, byte: u8, out: &mut VecDeque<u8>) -> bool {
        if !matches!(
            self.cfg.profile,
            Profile::Qualcomm | Profile::Wcn | Profile::Peach
        ) {
            return false;
        }
        if self.cfg.profile == Profile::Qualcomm
            && line.flow == Flow::Hold
            && matches!((line.baud, byte), (2400, 0xc0) | (115_200, 0xfc))
        {
            self.pulses.push((line.baud, byte));
            self.powered = byte == 0xfc;
            self.baud = 115_200;
            self.wait_baud = None;
            self.staged.clear();
            return true;
        }
        if !matches!(byte, 0xfc..=0xfe) {
            return false;
        }
        self.controls.push(byte);
        if byte == 0xfd {
            if let Some(Fault::IgnoreWake(n)) = self.fault
                && n != 0
            {
                self.fault = (n > 1).then_some(Fault::IgnoreWake(n - 1));
            } else {
                out.push_back(0xfc);
            }
        }
        true
    }
    fn byte(&mut self, line: Line, byte: u8, out: &mut VecDeque<u8>) {
        if self.raw.is_empty() && self.control(line, byte, out) {
            return;
        }
        if !self.powered || line.baud != self.baud {
            self.errors += 1;
            return;
        }
        self.raw.push(byte);
        if self.raw[0] == 0x31 && self.cfg.profile == Profile::Peach {
            if self.raw.len() > 4 && self.raw.len() == 5 + usize::from(self.raw[4]) {
                let raw = core::mem::take(&mut self.raw);
                self.request(&raw[2..], out);
            }
            return;
        }
        let Some(kind) = PacketType::from_u8(self.raw[0]) else {
            self.errors += 1;
            self.raw.clear();
            return;
        };
        let data = &self.raw[1..];
        let Some(length) = kind.payload_len(data) else {
            return;
        };
        if length + kind.header_len() > data.len() {
            return;
        }
        let raw = core::mem::take(&mut self.raw);
        if kind == PacketType::Command {
            self.command(line, &raw[1..], out);
        } else {
            if kind == PacketType::Acl {
                self.hci.acl(&raw[1..], self.time);
                self.advance(self.time, out);
            }
            self.data.push((kind, raw[1..].to_vec()));
        }
    }
}
impl Peer for Radio {
    fn switched(&mut self, line: Line, out: &mut VecDeque<u8>) {
        if line.baud == self.baud && line.flow != Flow::Hold {
            out.extend(self.held.drain(..));
        }
        // Nothing arrives across a speed change of the receiver.
        if self.wait_baud == Some(line.baud) && !out.is_empty() {
            self.errors += 1;
            out.clear();
        }
        if self.wait_baud == Some(line.baud) && line.flow == Flow::RtsCts {
            self.wait_baud = None;
            self.vendor(out, &[0x92, 1]);
        }
    }
    fn receive(&mut self, line: Line, data: &[u8], out: &mut VecDeque<u8>) {
        for &byte in data {
            self.byte(line, byte, out);
        }
    }
}

/// Serial peer including the host FIFO model and a removal counter.
pub struct Model {
    /// UART model. Access the far-end controller through `serial.peer`.
    pub serial: uart_model::Model<Radio>,
    access: u64,
    limit: u64,
}
impl Model {
    /// Connect a synthetic radio.
    pub fn new(cfg: ModelConfig) -> Self {
        let serial = uart_model::Model::new(
            uart_model::ModelConfig {
                width: cfg.width,
                ..uart_model::ModelConfig::default()
            },
            Radio::new(cfg),
        );
        Self {
            serial,
            access: 0,
            limit: u64::MAX,
        }
    }
    /// Initial controller settings.
    pub const fn config(&self) -> &ModelConfig {
        self.serial.peer.config()
    }
    /// Fail the next matching request.
    pub fn inject(&mut self, f: Fault) {
        self.serial.peer.inject(f);
    }
    /// Remove the serial port.
    pub fn vanish(&mut self) {
        self.serial.vanish();
    }
    /// Disappear before operation `limit + 1`.
    pub const fn vanish_after(&mut self, limit: u64) {
        self.limit = limit;
    }
    /// Number of UART calls observed.
    pub const fn calls(&self) -> u64 {
        self.access
    }
    fn step(&mut self) {
        if self.access >= self.limit {
            self.vanish();
        }
        self.access = self.access.saturating_add(1);
    }
}
impl Uart for Model {
    type Error = Kind;
    fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
    ) -> impl Future<Output = Result<(), Kind>> {
        self.step();
        self.serial.set_line(h, line)
    }
    fn read(&mut self, dst: &mut [u8]) -> Result<usize, Kind> {
        self.step();
        self.serial.read(dst)
    }
    fn write(&mut self, src: &[u8]) -> Result<usize, Kind> {
        self.step();
        self.serial.write(src)
    }
    fn tx_idle(&mut self) -> Result<bool, Kind> {
        self.step();
        self.serial.tx_idle()
    }
}

/// Independent digital GPIO pins for radio power tests.
#[derive(Default)]
pub struct Pins {
    /// Physical levels.
    pub levels: [bool; 32],
    /// Successful output transitions.
    pub changes: Vec<(u8, bool)>,
    /// Simulate removal of the GPIO bank.
    pub gone: bool,
}
impl Gpio for Pins {
    type Pin = u8;
    type Error = Kind;
    fn get(&self, pin: u8) -> Result<bool, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        self.levels
            .get(usize::from(pin))
            .copied()
            .ok_or(Kind::Invalid)
    }
    fn set(&mut self, pin: u8, high: bool) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        *self.levels.get_mut(usize::from(pin)).ok_or(Kind::Invalid)? = high;
        self.changes.push((pin, high));
        Ok(())
    }
}
