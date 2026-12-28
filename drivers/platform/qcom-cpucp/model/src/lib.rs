//! A control processor with its mailbox, SCMI firmware and logs. One model
//! has the performance protocol of PDP0 and the vendor protocol of CPUCP.
#![forbid(unsafe_code)]
use hw::{Instant, time::us};
use qcom_cpucp::regs;
use scmi::{Header, Kind, base, common, perf, shmem};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Doorbells to the processor.
pub const TX: usize = 0;
/// Doorbells from the processor.
pub const RX: usize = 0x1000;
/// Memory of the requests, 0x200 bytes.
pub const REQUESTS: usize = 0x6000;
/// Memory of the events, 0x200 bytes.
pub const EVENTS: usize = 0x6200;
/// Fast channel of domain 0, then its doorbell.
pub const FAST: usize = 0x6400;
/// Two log buffers of [`LOG_BYTES`].
pub const LOG: usize = 0x7000;
/// Bytes of a log buffer.
pub const LOG_BYTES: usize = 0x400;
/// Counters: header, then [`NAMES`] and [`VALUES`].
pub const TELEMETRY: usize = LOG + 2 * LOG_BYTES;
/// Names of the counters.
pub const NAMES: usize = TELEMETRY + 0x40;
/// Values of the counters.
pub const VALUES: usize = NAMES + 16 * COUNTERS;
/// Number of counters.
pub const COUNTERS: usize = 64;
const END: usize = VALUES + 8 * COUNTERS;

/// The firmware.
#[derive(Clone, Debug)]
pub struct ModelConfig {
    /// Version of the performance protocol.
    pub version: u32,
    /// Attribute flags of each domain.
    pub flags: u32,
    /// Bytes of a channel.
    pub bytes: usize,
    /// Time to answer.
    pub answer_us: u64,
    /// Levels of both domains: performance, power, latency, kHz, index.
    pub levels: Vec<[u32; 5]>,
    /// Levels in one reply.
    pub batch: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x4_0000,
            flags: 1 << 31 | 1 << 30 | 1 << 27 | 1 << 25,
            bytes: 0x80,
            answer_us: 40,
            levels: (0..10u32)
                .map(|i| [100 + 10 * i, 5 * i, 30, 384_000 + 100_000 * i, i])
                .collect(),
            batch: 4,
        }
    }
}
/// A fault of the firmware, for the next command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// It does not answer until [`Injection::Wake`].
    Hang,
    /// It answers what it still has.
    Wake,
    /// Refuse with this status.
    Refuse(i32),
    /// Set the error bit.
    ChannelError,
    /// Answer with a wrong token.
    WrongToken,
    /// Report this length.
    Length(u32),
    /// Change the counters for this many microseconds.
    Busy(u64),
    /// Change them once while a value is read.
    Tear,
}
/// The processor.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    words: Vec<u32>,
    pending: Option<Instant>,
    hung: bool,
    fault: Option<Injection>,
    busy: Option<u64>,
    busy_until: Option<Instant>,
    tear: bool,
    status: u64,
    map: u64,
    enable: u64,
    /// Level of each domain as set.
    pub level: [u32; 2],
    /// Highest and lowest level of each domain.
    pub limits: [(u32, u32); 2],
    /// Vendor commands: message, algorithm, parameter and value.
    pub commands: Vec<(u8, u64, u32, Vec<u32>)>,
    /// Answers to vendor reads.
    pub answers: BTreeMap<(u64, u32), Vec<u32>>,
    /// Values rung on each channel.
    pub rings: Vec<(u8, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// A running firmware with idle channels.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut words = vec![0; END / 4];
        words[(REQUESTS + shmem::STATUS) / 4] = shmem::STATUS_FREE;
        words[(EVENTS + shmem::STATUS) / 4] = shmem::STATUS_FREE;
        for (at, v) in [(0, 0x5445_4c45), (1, 1), (6, 8 | 2 << 16), (7, COUNTERS)] {
            words[TELEMETRY / 4 + at] = v as u32;
        }
        words[TELEMETRY / 4 + 8] = 0x8800_0000 + NAMES as u32;
        words[TELEMETRY / 4 + 10] = 0x8800_0000 + VALUES as u32;
        words[VALUES / 4..].fill(u32::MAX);
        Self {
            cfg,
            presence: Presence::new(END),
            words,
            pending: None,
            hung: false,
            fault: None,
            busy: None,
            busy_until: None,
            tear: false,
            status: 0,
            map: 0,
            enable: 0,
            level: [0; 2],
            limits: [(0, 0); 2],
            commands: Vec::new(),
            answers: BTreeMap::new(),
            rings: Vec::new(),
        }
    }
    /// The firmware.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove the block.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Apply an event.
    pub const fn inject(&mut self, event: Injection) {
        match event {
            Injection::Hang => self.hung = true,
            Injection::Wake => self.hung = false,
            Injection::Busy(us) => self.busy = Some(us),
            Injection::Tear => self.tear = true,
            other => self.fault = Some(other),
        }
    }
    /// Ring a channel towards the CPUs.
    pub fn ring(&mut self, channel: u8, command: u64) {
        let at = (RX + regs::DATA.at(usize::from(channel), 8).offset) / 4;
        self.words[at] = command as u32;
        self.words[at + 1] = (command >> 32) as u32;
        self.status |= 1 << channel;
    }
    /// Report an event and ring its channel.
    pub fn notify(&mut self, channel: u8, protocol: u8, message: u8, payload: &[u32]) {
        let header = Header {
            protocol,
            message,
            kind: Kind::Notification,
            token: 0,
        };
        let at = EVENTS / 4;
        self.words[at + shmem::HEADER / 4] = header.pack();
        self.words[at + shmem::LENGTH / 4] = shmem::length(payload.len());
        let to = at + shmem::PAYLOAD / 4;
        self.words[to..to + payload.len()].copy_from_slice(payload);
        self.words[at + shmem::STATUS / 4] = 0;
        self.ring(channel, 1);
    }
    /// A word of the model, by its offset.
    pub fn word(&self, offset: usize) -> u32 {
        self.words[offset / 4]
    }
    /// Set a counter.
    pub fn count(&mut self, id: usize, name: [u8; 16], value: u64) {
        for (i, b) in name.as_chunks::<4>().0.iter().enumerate() {
            self.words[NAMES / 4 + 4 * id + i] = u32::from_le_bytes(*b);
        }
        self.words[VALUES / 4 + 2 * id] = value as u32;
        self.words[VALUES / 4 + 2 * id + 1] = (value >> 32) as u32;
    }
    /// Write text to a log buffer and set the marker of CPUCP.
    pub fn log(&mut self, buffer: usize, text: &[u8]) {
        let start = if buffer == 0 { 4 } else { 0 };
        let base = LOG + buffer * LOG_BYTES + start;
        for (i, b) in text.iter().enumerate() {
            let at = base + i;
            let mut w = self.words[at / 4].to_le_bytes();
            w[at % 4] = *b;
            self.words[at / 4] = u32::from_le_bytes(w);
        }
        self.words[LOG / 4] = (buffer * LOG_BYTES + start + text.len()) as u32;
    }
    fn perf(&mut self, message: u8, ask: &[u32]) -> Result<Vec<u32>, i32> {
        let arg = |i: usize| ask.get(i).copied().ok_or(-2);
        let domain = || match arg(0)? {
            d @ (0 | 1) => Ok(d as usize),
            _ => Err(-4),
        };
        let indexed = self.cfg.flags & 1 << 25 != 0 && self.cfg.version >> 16 >= 4;
        let value = |l: &[u32; 5]| if indexed { l[4] } else { l[0] };
        let known = |v: u32| {
            let any = self.cfg.levels.iter().any(|l| value(l) == v);
            any.then_some(v).ok_or(-5)
        };
        Ok(match message {
            common::VERSION => vec![self.cfg.version],
            common::ATTRIBUTES => vec![2 | 1 << 16, 0, 0, 0],
            common::MESSAGE_ATTRIBUTES => {
                vec![u32::from(matches!(
                    arg(0)? as u8,
                    perf::LEVEL_SET | perf::LIMITS_SET
                ))]
            }
            perf::DOMAIN_ATTRIBUTES => {
                let name = [*b"cpu-", [b'0' + domain()? as u8, 0, 0, 0]];
                let [a, b] = name.map(u32::from_le_bytes);
                vec![self.cfg.flags, 100, 1_284_000, 190, a, b, 0, 0]
            }
            perf::DESCRIBE_LEVELS => {
                domain()?;
                let rest = self.cfg.levels.get(arg(1)? as usize..).ok_or(-5)?;
                let n = rest.len().min(self.cfg.batch);
                let size = if self.cfg.version >> 16 >= 4 { 5 } else { 3 };
                let mut v = vec![n as u32 | ((rest.len() - n) as u32) << 16];
                v.extend(rest[..n].iter().flat_map(|l| &l[..size]));
                v
            }
            perf::LEVEL_SET => {
                self.level[domain()?] = known(arg(1)?)?;
                vec![]
            }
            perf::LEVEL_GET => vec![self.level[domain()?]],
            perf::LIMITS_SET => {
                self.limits[domain()?] = (known(arg(1)?)?, known(arg(2)?)?);
                vec![]
            }
            perf::NOTIFY_LEVEL | perf::NOTIFY_LIMITS => {
                domain()?;
                vec![]
            }
            perf::DESCRIBE_FAST_CHANNEL => {
                if domain()? != 0 {
                    return Err(-1);
                }
                let bytes = if arg(1)? == u32::from(perf::LEVEL_SET) {
                    4
                } else {
                    8
                };
                let bell = FAST as u32 + 0x10;
                vec![
                    1 | 2 << 1,
                    100,
                    FAST as u32,
                    0,
                    bytes,
                    bell,
                    0,
                    1,
                    0,
                    0xff00,
                    0,
                ]
            }
            _ => return Err(-1),
        })
    }
    fn vendor(&mut self, message: u8, ask: &[u32]) -> Result<Vec<u32>, i32> {
        let [0, low, high, id, value @ ..] = ask else {
            return Err(-2);
        };
        let algorithm = u64::from(*low) | u64::from(*high) << 32;
        self.commands
            .push((message, algorithm, *id, value.to_vec()));
        match message {
            0x10 | 0x12 | 0x13 => Ok(vec![]),
            0x11 => self.answers.get(&(algorithm, *id)).cloned().ok_or(-4),
            _ => Err(-1),
        }
    }
    fn answer(&mut self) {
        let at = REQUESTS / 4;
        let word = self.words[at + shmem::HEADER / 4];
        let n = shmem::words(self.words[at + shmem::LENGTH / 4]);
        let from = at + shmem::PAYLOAD / 4;
        let ask = self.words[from..from + n].to_vec();
        let fault = self.fault.take();
        let header = Header::unpack(word).expect("a command");
        assert_eq!(header.kind, Kind::Command);
        let reply = match (fault, header.protocol, header.message) {
            (Some(Injection::Refuse(e)), ..) => Err(e),
            (_, perf::PROTOCOL, m) => self.perf(m, &ask),
            (_, 0x80, m) => self.vendor(m, &ask),
            (_, base::PROTOCOL, base::DISCOVER_SUB_VENDOR) => {
                Ok([*b"CPUC", *b"P\0\0\0"].map(u32::from_le_bytes).to_vec())
            }
            _ => Err(-1),
        };
        let (status, mut words) = match reply {
            Ok(w) => (0, w),
            Err(e) => (e.cast_unsigned(), vec![]),
        };
        // Names are 16 bytes long.
        if header.protocol == base::PROTOCOL {
            words.resize(4, 0);
        }
        words.insert(0, status);
        assert!(shmem::PAYLOAD + 4 * words.len() <= self.cfg.bytes, "reply");
        self.words[from..from + words.len()].copy_from_slice(&words);
        self.words[at + shmem::LENGTH / 4] = match fault {
            Some(Injection::Length(v)) => v,
            _ => shmem::length(words.len()),
        };
        if fault == Some(Injection::WrongToken) {
            self.words[at + shmem::HEADER / 4] = word ^ 1 << 18;
        }
        let error = fault == Some(Injection::ChannelError);
        self.words[at + shmem::STATUS / 4] = shmem::STATUS_FREE | u32::from(error) << 1;
        if self.words[at + shmem::FLAGS / 4] & shmem::FLAG_INTERRUPT != 0 {
            self.ring(0, 0);
        }
    }
    // The firmware makes the number odd, changes values, makes it even.
    fn sequence(&mut self, now: Instant) {
        let at = (TELEMETRY + regs::SEQUENCE.offset) / 4;
        if let Some(t) = self.busy.take() {
            self.words[at] |= 1;
            self.busy_until = Some(now + us(t));
        }
        if self.busy_until.is_some_and(|t| t <= now) {
            self.busy_until = None;
            self.words[at] += 1;
        }
    }
    fn settle(&mut self, now: Instant) {
        if !self.hung && self.pending.is_some_and(|t| t <= now) {
            self.pending = None;
            self.answer();
        }
    }
}
const fn half(v: u64, upper: bool) -> u32 {
    (if upper { v >> 32 } else { v }) as u32
}
fn put(v: &mut u64, upper: bool, half: u32) {
    let shift = if upper { 32 } else { 0 };
    *v = *v & !(0xffff_ffff << shift) | u64::from(half) << shift;
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.settle(cx.now());
        let upper = o % 8 == 4;
        if o == TELEMETRY + regs::SEQUENCE.offset {
            self.sequence(cx.now());
        }
        if o >= VALUES && core::mem::take(&mut self.tear) {
            self.words[(TELEMETRY + regs::SEQUENCE.offset) / 4] += 2;
        }
        if (RX..REQUESTS).contains(&o) {
            let r = (o - RX) & !7;
            if r == regs::STATUS.offset {
                return half(self.status, upper);
            } else if r == regs::MAP.offset {
                return half(self.map, upper);
            } else if r == regs::ENABLE.offset {
                return half(self.enable, upper);
            }
        }
        self.words[o / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        self.settle(cx.now());
        let upper = o % 8 == 4;
        if (RX..REQUESTS).contains(&o) {
            let r = (o - RX) & !7;
            if r == regs::CLEAR.offset {
                self.status &= !(u64::from(v) << if upper { 32 } else { 0 });
            } else if r == regs::MAP.offset {
                put(&mut self.map, upper, v);
            } else if r == regs::ENABLE.offset {
                // Only eight channels exist.
                put(&mut self.enable, upper, v);
                self.enable &= 0xff;
            }
            return;
        }
        if o < RX {
            if upper && (0x100..0x140).contains(&o) {
                let channel = ((o - 0x104) / 8) as u8;
                self.rings.push((channel, v));
                if channel == 0 {
                    self.pending = Some(cx.now() + us(self.cfg.answer_us));
                }
            }
            return;
        }
        self.words[o / 4] = v;
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.status & self.map & self.enable != 0
    }
}
