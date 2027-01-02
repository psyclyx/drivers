//! # halos-rmi4-model
//!
//! A Synaptics RMI4 touchpad as it looks from an SMBus, for tests: an
//! [`i2c_model::Target`], so it sits on any simulated bus.
//!
//! * the SMBus protocol: the version byte, which also switches the pad from
//!   PS/2 to SMBus; the mapping table; block reads and writes through it,
//!   with a NAK for what the table does not allow;
//! * 64K registers in pages with a page description table, and behind them
//!   F01 (status, control, interrupt status cleared by reading), F11 or F12
//!   with up to ten contacts, F30 or F3A pins, F03 with a queue and, if the
//!   test attaches one, a PS/2 device that answers what is sent to it;
//! * attention: [`Rmi4Model::take_attention`] says whether the pad would
//!   have sent a Host Notify since the last time. A test behind a
//!   controller model hands that on to the controller;
//! * faults: another protocol version, NAKs, a restart
//!   ([`Rmi4Model::restart`]) and [`Rmi4Model::vanish`].
//!
//! It decodes with the driver's `wire` types where those are plain layouts
//! (mapping entries, table entries); what it does is written here.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::VecDeque;

use i2c_model::Target;
use rmi4::wire::map::{self, Entry};
use rmi4::wire::pdt::{self, Function};

/// A contact as the pad counts it: Y from the near edge.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Touch {
    /// From the left.
    pub x: u16,
    /// From the near edge.
    pub y: u16,
    /// How strong.
    pub z: u8,
    /// How wide, in sensor lines.
    pub wx: u8,
    /// How high, in sensor lines.
    pub wy: u8,
    /// Too large for a finger. Only an F12 says so.
    pub palm: bool,
}

/// What the pad is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// The protocol version.
    pub version: u8,
    /// F12 instead of F11.
    pub f12: bool,
    /// F3A instead of F30.
    pub f3a: bool,
    /// There is an F03.
    pub pass: bool,
    /// Which of the first eight pins are buttons.
    pub buttons: u8,
    /// The largest X and Y.
    pub max: [u16; 2],
    /// Its size in tenths of a millimetre.
    pub size: [u16; 2],
}

impl ModelConfig {
    /// A clickpad of 96 by 52 mm with five contacts on an F11, one button
    /// under it on pin 0, and a pointing stick whose three buttons are on
    /// pins 3 to 5.
    #[must_use]
    pub const fn clickpad() -> Self {
        Self {
            version: 2,
            f12: false,
            f3a: false,
            pass: true,
            buttons: 0b0011_1001,
            max: [1936, 1057],
            size: [960, 520],
        }
    }
    /// The same pad with the newer functions.
    #[must_use]
    pub const fn newer() -> Self {
        Self {
            version: 3,
            f12: true,
            f3a: true,
            ..Self::clickpad()
        }
    }
}

/// How many contacts there are.
pub const CONTACTS: usize = 5;
/// The bytes of the product's name.
pub const PRODUCT: &[u8; 10] = b"TM0000-001";
/// The firmware's number.
pub const FIRMWARE: u32 = 0x0012_3456;

const F34: Function = function(0x34, 0, [0xd0, 0xc9, 0xd8, 0xd9], 1);
const F01: Function = function(0x01, 0, [0x90, 0xc8, 0x60, 0x00], 1);
const SENSOR: Function = function(0x11, 0, [0xa8, 0xca, 0x70, 0x06], 2);
const PINS: Function = function(0x30, 0, [0x40, 0, 0x50, 0x48], 1);
const F03: Function = function(0x03, 0, [0x10, 0, 0x18, 0x20], 1);

const fn function(number: u8, page: u16, at: [u16; 4], sources: u8) -> Function {
    let p = page << 8;
    Function {
        number,
        version: 0,
        query: p | at[0],
        command: p | at[1],
        control: p | at[2],
        data: p | at[3],
        sources,
        first: 0,
    }
}

const fn on_page(f: Function, page: u16) -> Function {
    let p = page << 8;
    Function {
        query: p | f.query,
        command: p | f.command,
        control: p | f.control,
        data: p | f.data,
        ..f
    }
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Entries of the mapping table written.
    pub mapped: u64,
    /// Registers written by the host, other than to the table.
    pub written: u64,
    /// Transfers refused.
    pub naks: u64,
}

type Device = Box<dyn FnMut(u8) -> Vec<u8>>;

/// The pad.
pub struct Rmi4Model {
    cfg: ModelConfig,
    registers: Vec<u8>,
    functions: Vec<Function>,
    table: [Entry; map::SIZE],
    /// Registers that are longer than one byte, for the descriptors.
    long: Vec<(u16, Vec<u8>)>,
    /// It has been asked for its version since it was reset.
    speaks: bool,
    gone: bool,
    /// Transfers to refuse.
    deaf: u32,
    queue: VecDeque<(u8, u8)>,
    device: Option<Device>,
    sent: Vec<u8>,
    attention: bool,
    stats: Stats,
    // The transfer.
    got: Vec<u8>,
    answer: VecDeque<u8>,
}

impl core::fmt::Debug for Rmi4Model {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Rmi4Model")
            .field("cfg", &self.cfg)
            .field("speaks", &self.speaks)
            .field("stats", &self.stats)
            .finish_non_exhaustive()
    }
}

/// Places in the queue of the F03.
const QUEUE: u8 = 8;

impl Rmi4Model {
    /// A pad that has just been reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let sensor = Function {
            number: if cfg.f12 { 0x12 } else { 0x11 },
            ..SENSOR
        };
        let pins = Function {
            number: if cfg.f3a { 0x3a } else { 0x30 },
            ..on_page(PINS, 1)
        };
        // As they are in the table; the pins' page comes after the sensor's.
        let mut functions = vec![F34, F01, sensor, pins];
        if cfg.pass {
            functions.push(on_page(F03, 2));
        }
        let mut first = 0;
        for f in &mut functions {
            f.first = first;
            first += f.sources;
        }
        let mut out = Self {
            cfg,
            registers: vec![0; 0x1_0000],
            functions,
            table: [Entry::default(); map::SIZE],
            long: Vec::new(),
            speaks: false,
            gone: false,
            deaf: 0,
            queue: VecDeque::new(),
            device: None,
            sent: Vec::new(),
            attention: false,
            stats: Stats::default(),
            got: Vec::new(),
            answer: VecDeque::new(),
        };
        out.power_on();
        out
    }
    /// A PS/2 device behind it: what it answers to each byte.
    #[must_use]
    pub fn with_device(mut self, device: impl FnMut(u8) -> Vec<u8> + 'static) -> Self {
        self.device = Some(Box::new(device));
        self
    }
    /// How it was built.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// What has happened.
    #[must_use]
    pub const fn stats(&self) -> Stats {
        self.stats
    }
    /// A register.
    #[must_use]
    pub fn register(&self, address: u16) -> u8 {
        self.registers[usize::from(address)]
    }
    /// The function with this number.
    #[must_use]
    pub fn function(&self, number: u8) -> Option<Function> {
        self.functions.iter().find(|f| f.number == number).copied()
    }
    /// What the host has sent to the device behind the pad.
    #[must_use]
    pub fn sent(&self) -> &[u8] {
        &self.sent
    }

    fn put(&mut self, address: u16, bytes: &[u8]) {
        let at = usize::from(address);
        self.registers[at..at + bytes.len()].copy_from_slice(bytes);
    }

    /// Every register as after a reset.
    fn power_on(&mut self) {
        self.registers.fill(0);
        self.long.clear();
        self.table = [Entry::default(); map::SIZE];
        self.speaks = false;
        self.queue.clear();
        self.attention = false;
        let mut places = [0u8; 256];
        for f in self.functions.clone() {
            let page = (f.query >> 8) as u8;
            let i = &mut places[usize::from(page)];
            let at = pdt::address(page, *i).unwrap();
            *i += 1;
            self.put(at, &f.encode());
        }
        // F01: restarted, doze registers, firmware number.
        self.put(F01.data, &[0x80]);
        // All enabled but the pass-through.
        let all = self.functions.iter().filter(|f| f.number != 0x03);
        let mask = all.fold(0, |m, f| m | f.mask());
        self.put(F01.control, &[0, mask as u8, 3, 30, 5]);
        let mut q = [0; 26];
        q[..2].copy_from_slice(&[1, 0b1110_0000]);
        q[11..21].copy_from_slice(PRODUCT);
        // Query 42: more queries; one byte of them: a build id.
        q[21..24].copy_from_slice(&[1, 1, 0b10]);
        self.put(F01.query, &q);
        // A register of its own, although its address is inside the name.
        let firmware = FIRMWARE.to_le_bytes()[..3].to_vec();
        self.long.push((F01.query + 17, firmware));
        let [[x0, x1], [y0, y1]] = self.cfg.max.map(u16::to_le_bytes);
        let [[w0, w1], [h0, h1]] = self.cfg.size.map(u16::to_le_bytes);
        if self.cfg.f12 {
            // A general query, then three descriptors.
            let q = SENSOR.query;
            // Queries 0 and 1, and 29 with the resolution.
            self.put(q, &[1]);
            self.descriptor(q + 1, &[0, 0b11, 0, 0, 1 << 5], &[1, 1, 30, 1, 1, 1]);
            let resolution = self.cfg.max[0] / (self.cfg.size[0] / 10);
            self.put(q + 31, &[resolution as u8]);
            self.descriptor(q + 4, &[0, 0, 1], &[14, 0x8f, 0x00]);
            // Data 0, 1 and 5.
            let s = [2, 1, (CONTACTS * 8) as u8, 0x1f, 10, 0x1f];
            self.descriptor(q + 7, &[0, 0b10_0011], &s);
            self.put(
                SENSOR.control,
                &[x0, x1, y0, y1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            );
        } else {
            self.put(
                SENSOR.query,
                &[
                    0b0011_0000,
                    0b0011_0000 | (CONTACTS as u8 - 1),
                    20,
                    12,
                    20, // 1 to 4
                    0,  // 5
                    0,
                    1,           // 7, 8: palms
                    0,           // 11
                    0b0011_0000, // 12: information and size
                    1 << 3,      // 14: a clickpad
                    w0,
                    w1,
                    h0,
                    h1,
                ],
            );
            self.put(
                SENSOR.control,
                &[0x0a, 0, 19, 19, 0, 0, x0, x1, y0, y1, 0, 0],
            );
        }
        let pins = self.functions[3];
        let buttons = self.cfg.buttons;
        if self.cfg.f3a {
            self.put(pins.query, &[6, 0x3f]);
            self.put(pins.control, &[0, !buttons & 0x3f]);
        } else {
            self.put(pins.query, &[1 << 3, 6]);
            // Debounce, directions, pull-ups.
            self.put(pins.control, &[1, !buttons & 0x3f, 0x3f]);
        }
        self.put(pins.data, &[0x3f]);
        if let Some(f) = self.function(0x03) {
            self.put(f.query, &[0x11, QUEUE]);
        }
    }

    /// A descriptor at `address`: three registers, of which each is as long
    /// as it needs. They overlap in the address space, as the pad's do, so
    /// they are kept beside the registers.
    fn descriptor(&mut self, address: u16, presence: &[u8], structure: &[u8]) {
        // The size of the structure goes first in the presence register.
        let mut p = presence.to_vec();
        p[0] = structure.len() as u8;
        self.put(address, &[p.len() as u8]);
        self.long
            .retain(|l| l.0 != address + 1 && l.0 != address + 2);
        self.long.push((address + 1, p));
        self.long.push((address + 2, structure.to_vec()));
    }

    /// What an interrupt of this function does.
    fn raise(&mut self, number: u8) {
        let Some(f) = self.function(number) else {
            return;
        };
        let bit = f.first_mask() as u8;
        self.registers[usize::from(F01.data + 1)] |= bit;
        if self.register(F01.control + 1) & bit != 0 {
            self.attention = true;
        }
    }
    /// Would the pad have sent a Host Notify?
    pub fn take_attention(&mut self) -> bool {
        core::mem::take(&mut self.attention) && !self.gone
    }

    /// These are on the pad now; a contact keeps its place.
    pub fn touch(&mut self, all: &[Option<Touch>]) {
        let mut data = vec![];
        if self.cfg.f12 {
            data.extend([0, 0]);
            for i in 0..CONTACTS {
                let t = all.get(i).copied().flatten();
                let kind = t.map_or(0, |t| if t.palm { 3 } else { 1 });
                let t = t.unwrap_or_default();
                let ([x0, x1], [y0, y1]) = (t.x.to_le_bytes(), t.y.to_le_bytes());
                data.extend([kind, x0, x1, y0, y1, t.z, t.wx, t.wy]);
            }
        } else {
            let mut states = [0u8; CONTACTS.div_ceil(4)];
            for i in (0..CONTACTS).filter(|i| matches!(all.get(*i), Some(Some(_)))) {
                states[i / 4] |= 1 << (2 * (i % 4));
            }
            data.extend(states);
            for i in 0..CONTACTS {
                let t = all.get(i).copied().flatten().unwrap_or_default();
                data.extend([
                    (t.x >> 4) as u8,
                    (t.y >> 4) as u8,
                    (t.x & 15) as u8 | ((t.y & 15) << 4) as u8,
                    t.wx & 15 | t.wy << 4,
                    t.z,
                ]);
            }
        }
        self.put(SENSOR.data, &data);
        self.raise(if self.cfg.f12 { 0x12 } else { 0x11 });
    }
    /// These pins are buttons that are down.
    pub fn press(&mut self, down: u8) {
        let pins = self.functions[3];
        self.put(pins.data, &[!down & 0x3f]);
        self.raise(pins.number);
    }
    /// The device behind the pad says this.
    pub fn pass(&mut self, bytes: &[u8]) {
        for b in bytes {
            if self.queue.len() < usize::from(QUEUE) {
                self.queue.push_back((1, *b));
            }
        }
        if !bytes.is_empty() {
            self.raise(0x03);
        }
    }
    /// A byte that came with a wrong parity.
    pub fn pass_broken(&mut self, byte: u8) {
        self.queue.push_back((0x81, byte));
        self.raise(0x03);
    }
    /// The pad loses its power for a moment, or the PS/2 side resets it.
    pub fn reset(&mut self) {
        self.power_on();
    }
    /// It restarts by itself, keeps speaking SMBus and says so.
    pub fn restart(&mut self) {
        self.power_on();
        self.speaks = true;
        self.raise(0x01);
    }
    /// Refuse the next `n` transfers.
    pub fn refuse(&mut self, n: u32) {
        self.deaf = n;
    }
    /// It is not there any more.
    pub fn vanish(&mut self) {
        self.gone = true;
    }

    /// From a long register; nothing if there is none at `address`.
    fn long_read(&self, address: u16, n: u8) -> Vec<u8> {
        let inside = |l: &&(u16, Vec<u8>)| l.0 == address;
        let Some((_, b)) = self.long.iter().find(inside) else {
            return Vec::new();
        };
        let mut out = b.clone();
        out.resize(usize::from(n), 0);
        out
    }
    fn load(&mut self, address: u16, n: u8) -> Vec<u8> {
        let mut out = self.long_read(address, n);
        if out.is_empty() {
            let at = usize::from(address);
            out = (0..usize::from(n))
                .map(|i| self.registers.get(at + i).copied().unwrap_or(0))
                .collect();
        }
        let has = |at: u16| (address..address.saturating_add(u16::from(n))).contains(&at);
        if has(F01.data + 1) {
            self.registers[usize::from(F01.data + 1)] = 0;
        }
        if let Some(f) = self.function(0x03).filter(|f| has(f.data + 2)) {
            let from = usize::from(f.data + 2 - address);
            for place in out[from..].as_chunks_mut::<2>().0 {
                let (status, data) = self.queue.pop_front().unwrap_or_default();
                place.copy_from_slice(&[status, data]);
            }
        }
        out
    }
    fn store(&mut self, address: u16, bytes: &[u8]) {
        self.stats.written += bytes.len() as u64;
        if self.function(0x03).is_some_and(|f| f.data == address) {
            for b in bytes {
                self.sent.push(*b);
                let answer = self.device.as_mut().map(|d| d(*b)).unwrap_or_default();
                self.pass(&answer);
            }
            return;
        }
        // Queries cannot be written.
        let query = |at: u16| {
            let of = |f: &Function| (f.query..f.query + 21).contains(&at);
            self.functions.iter().any(|f| f.number == 1 && of(f))
        };
        for (at, b) in (address..).zip(bytes) {
            if !query(at) {
                self.registers[usize::from(at)] = *b;
            }
        }
        if address == F01.control && bytes[0] & 0x80 != 0 {
            self.registers[usize::from(F01.data)] &= !0x80;
        }
    }
    fn refused(&mut self) -> bool {
        self.stats.naks += 1;
        false
    }
}

impl Target for Rmi4Model {
    fn start(&mut self, read: bool) -> bool {
        if self.gone {
            return false;
        }
        if !read {
            self.got.clear();
            if self.deaf > 0 {
                self.deaf -= 1;
                return self.refused();
            }
            return true;
        }
        let Some(&code) = self.got.first() else {
            return self.refused();
        };
        self.answer.clear();
        if code == map::VERSION {
            self.speaks = true;
            self.answer.push_back(self.cfg.version - 1);
            return true;
        }
        let entry = self.table.get(usize::from(code)).copied();
        let Some(e) = entry.filter(|e| self.speaks && e.count > 0) else {
            return self.refused();
        };
        let b = self.load(e.address, e.count);
        self.answer.push_back(e.count);
        self.answer.extend(b);
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.got.is_empty() && !self.speaks && byte != map::VERSION {
            return self.refused();
        }
        self.got.push(byte);
        true
    }
    fn read(&mut self) -> u8 {
        self.answer.pop_front().unwrap_or(0xff)
    }
    fn stop(&mut self) {
        let got = core::mem::take(&mut self.got);
        let [code, n, ref bytes @ ..] = got[..] else {
            return;
        };
        if usize::from(n) != bytes.len() || bytes.is_empty() {
            return;
        }
        if let Some(i) = code.checked_sub(map::TABLE).map(usize::from) {
            if let (Some(e), Ok(b)) = (self.table.get_mut(i), bytes.try_into()) {
                *e = Entry::decode(b);
                self.stats.mapped += 1;
            }
            return;
        }
        let entry = self.table.get(usize::from(code)).copied();
        if let Some(e) = entry.filter(|e| e.flags & map::WRITE != 0) {
            self.store(e.address, bytes);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.attention && !self.gone
    }
}
