//! DMA-visible secure OS model. The FF-A endpoint consumes each
//! fragment from the real TX page and publishes opaque handles.
#![forbid(unsafe_code)]
use hw::{BusAddr, Segment};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::Registers;
pub use smccc_model::{COMPLETE, CONDUIT, ENTER};
use std::collections::{BTreeMap, VecDeque};
use trusty::Id;
use trusty_smc::{IrqHandle, ffa::Op, wire};
/// SMC adapter using the simulator's DMA-visible boundary.
pub type Conduit<'a, M> = smccc_model::Conduit<'a, M, Model>;
impl smccc_model::Endpoint for Model {
    fn input(&mut self, frame: Registers) {
        self.input = frame;
    }
    fn output(&self) -> Registers {
        self.output
    }
}
/// Firmware personality.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Maximum Trusty API, or all ones if unsupported.
    pub api: u32,
    /// Version response.
    pub ffa_version: u32,
    /// Caller ID.
    pub local: u16,
    /// Trusty endpoint ID.
    pub remote: u16,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            api: trusty::CURRENT,
            ffa_version: 0x1_0000,
            local: 19,
            remote: 0x8000,
        }
    }
}
/// A failure or response for the next matching operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Standard call status.
    Status(i32),
    /// ABIs that report an FF-A error.
    Ffa(i32),
    /// Corrupt one fragment offset.
    Offset,
    /// Complete a transfer before all constituents arrived.
    Early,
    /// Change the fragment cookie.
    Cookie,
    /// Reuse an outstanding handle.
    Duplicate,
}
/// A decoded FF-A memory grant.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Grant {
    /// Exclusive loan.
    pub lend: bool,
    /// Sender tag.
    pub tag: u64,
    /// Memory type and shareability.
    pub attributes: u8,
    /// Endpoint permissions.
    pub permissions: u8,
    /// Decoded constituent ranges.
    pub segments: Vec<Segment>,
}

struct Partial {
    lend: bool,
    size: u32,
    data: Vec<u8>,
    cookie: Id,
}
/// Secure endpoint, monitor and IRQ enumerator.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    input: Registers,
    output: Registers,
    mailbox: Option<(BusAddr, BusAddr)>,
    partial: Option<Partial>,
    next: u64,
    queue: VecDeque<Injection>,
    saved: Option<Registers>,
    /// Live memory grants.
    pub grants: BTreeMap<u64, Grant>,
    /// Complete trace including restarts.
    pub frames: Vec<Registers>,
    /// Pending IRQ assignments.
    pub lines: Vec<IrqHandle>,
    /// Version text.
    pub version: Vec<u8>,
    /// Panic text.
    pub panic: Vec<u8>,
    /// Resource table returned to virtio.
    pub table: Vec<u8>,
    /// Active virtio table in shared memory, if started.
    pub active: Option<BusAddr>,
    /// Queue kicks in device and queue notify ID order.
    pub kicks: Vec<(u32, u32)>,
    /// Registered log ring.
    pub log: Option<BusAddr>,
    /// Registered CPU priority table.
    pub scheduler: Option<BusAddr>,
    /// Whether all service and descriptor checks passed.
    pub valid: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Attach an unconfigured endpoint.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(8),
            input: [0; 8],
            output: [0; 8],
            mailbox: None,
            partial: None,
            next: 0x8800_0011_0000_0004,
            queue: VecDeque::new(),
            saved: None,
            grants: BTreeMap::new(),
            frames: Vec::new(),
            lines: Vec::new(),
            version: b"Trusty".to_vec(),
            panic: b"panic".to_vec(),
            table: Vec::new(),
            active: None,
            kicks: Vec::new(),
            log: None,
            scheduler: None,
            valid: true,
        }
    }
    /// Personality in use.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Queue one failure.
    pub fn inject(&mut self, x: Injection) {
        self.queue.push_back(x);
    }
    /// Disconnect the conduit.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Mapped mailboxes.
    pub const fn mailbox(&self) -> Option<(BusAddr, BusAddr)> {
        self.mailbox
    }
    /// Resolve a single contiguous object.
    pub fn physical(&self, id: Id) -> Option<BusAddr> {
        if self.cfg.api < 5 || self.cfg.api == u32::MAX {
            return Some(BusAddr(id.0 & 0x0000_ffff_ffff_f000));
        }
        let [s] = self.grants.get(&id.0)?.segments.as_slice() else {
            return None;
        };
        Some(s.addr)
    }
    fn status(&mut self, s: i32) {
        self.output[0] = u64::from(s.cast_unsigned());
    }
    fn fast(&mut self, op: u16) {
        let n = self.input[1] as u32;
        match op {
            3 => {
                self.output[0] = self
                    .lines
                    .iter()
                    .filter(|line| line.kind as u64 == self.input[2] && line.number >= n)
                    .map(|l| u64::from(l.number))
                    .min()
                    .unwrap_or(u64::MAX);
            }
            7 | 8 => {}
            10 | 14 => {
                let msg = if op == 10 { &self.version } else { &self.panic };
                self.output[0] = if n == u32::MAX {
                    msg.len() as u64
                } else {
                    msg.get(n as usize).copied().map_or(u64::MAX, u64::from)
                };
            }
            11 => {
                self.output[0] = if self.cfg.api == u32::MAX {
                    u64::MAX
                } else {
                    u64::from(n.min(self.cfg.api))
                }
            }
            _ => self.output[0] = u64::MAX,
        }
    }
    fn standard(&mut self, cx: &mut Ctx) {
        let mut frame = self.input;
        if matches!(frame[0], 0x3c00_0000 | 0x3c00_0002) {
            let Some(original) = self.saved.take() else {
                self.valid = false;
                self.status(-4);
                return;
            };
            frame = original;
        }
        if let Some(&Injection::Status(s)) = self.queue.front() {
            self.queue.pop_front();
            if matches!(
                s,
                wire::FIQ_INTERRUPTED | wire::INTERRUPTED | wire::CPU_IDLE
            ) || s == wire::BUSY && frame != self.input
            {
                self.saved = Some(frame);
            }
            self.status(s);
            return;
        }
        let [op, lo, hi, len, ..] = frame;
        let id = Id(lo | (hi << 32));
        let addr = self.physical(id);
        match op {
            0x3c00_0001 | 0x3200_0017 => {}
            0x3c00_0003 => {
                if lo == 0x3200_0019 {
                    self.kicks.push((hi as u32, len as u32));
                } else {
                    self.valid &= lo == 0;
                }
                self.status(wire::NOP_DONE);
            }
            0x3c00_0004 => {
                if let Some(a) = addr {
                    let cpus = cx.read_u32_le(a.offset(4));
                    self.valid &= cx.read_u32_le(a) == 12
                        && cx.read_u32_le(a.offset(8)) == 8
                        && 12 + u64::from(cpus) * 8 <= len;
                    self.scheduler = addr;
                } else {
                    self.status(-2);
                }
            }
            0x3c00_0005 => {
                self.valid &= addr.is_some() && self.scheduler == addr;
                self.scheduler = None;
            }
            0x3300_0000 => self.output[0] = 1,
            0x3300_0001 => {
                if let Some(a) = addr.filter(|_| len >= 4096) {
                    self.log = Some(a);
                    let n = len - 12;
                    cx.write_u32_le(a.offset(8), 1u32 << n.ilog2());
                } else {
                    self.status(-2);
                }
            }
            0x3300_0002 => {
                self.valid &= addr.is_some() && self.log == addr;
                self.log = None;
            }
            0x3200_0014 => {
                if let Some(a) = addr.filter(|_| self.table.len() <= len as usize) {
                    if !self.table.is_empty() {
                        cx.write(a, &self.table);
                    }
                    self.output[0] = self.table.len() as u64;
                } else {
                    self.status(-2);
                }
            }
            0x3200_0015 => {
                self.valid &= len as usize == self.table.len() && addr.is_some();
                self.active = addr;
            }
            0x3200_0016 => {
                self.valid &= self.active.is_none() || self.active == addr;
                self.active = None;
            }
            0x3200_0018 => self.kicks.push((lo as u32, hi as u32)),
            _ => self.status(-1),
        }
    }
    /// Publish bytes to the secure log ring, including wrap.
    pub fn append(&mut self, cx: &mut Ctx, bytes: &[u8]) {
        let addr = self.log.expect("log registered");
        let pos = addr.offset(4);
        let size = cx.read_u32_le(addr.offset(8));
        let mut put = cx.read_u32_le(pos);
        cx.write_u32_le(addr, put.wrapping_add(bytes.len() as u32));
        for byte in bytes {
            cx.write(addr.offset(12 + u64::from(put & (size - 1))), &[*byte]);
            put = put.wrapping_add(1);
        }
        cx.write_u32_le(pos, put);
    }

    fn decode(&self, p: &Partial) -> Option<Grant> {
        let data = &p.data;
        if data.len() < 80 || data.len() != p.size as usize {
            return None;
        }
        let word = |i| u32::from_le_bytes(data[i..i + 4].try_into().unwrap());
        let wide = |i| u64::from_le_bytes(data[i..i + 8].try_into().unwrap());
        let count = word(52) as usize;
        if word(0) as u16 != self.cfg.local
            || word(32) as u16 != self.cfg.remote
            || data[3..16] != [0; 13]
            || word(24) != 0
            || word(28) != 1
            || data[35] != 0
            || word(36) != 48
            || wide(40) != 0
            || wide(56) != 0
            || count != (data.len() - 64) / 16
            || !matches!(data[34], 1 | 2)
        {
            return None;
        }
        let mut segments = Vec::new();
        let mut total = 0;
        for i in (64..data.len()).step_by(16) {
            let pages = word(i + 8);
            if wide(i) & 4095 != 0 || pages == 0 || word(i + 12) != 0 {
                return None;
            }
            total += u64::from(pages);
            segments.push(Segment::new(BusAddr(wide(i)), pages.checked_mul(4096)?));
        }
        if total != u64::from(word(48)) {
            return None;
        }
        Some(Grant {
            lend: p.lend,
            tag: wide(16),
            attributes: data[2],
            permissions: data[34],
            segments,
        })
    }
    fn fail(&mut self, code: i32) {
        self.output[0] = u64::from(Op::Error.id().raw());
        self.output[2] = u64::from(code.cast_unsigned());
    }
    fn fragment(&mut self, cx: &Ctx, op: u16) {
        let Some((tx, _)) = self.mailbox else {
            self.fail(-3);
            return;
        };
        let (mut pending, n) = if op == 0x7b {
            let Some(p) = self.partial.take() else {
                self.fail(-2);
                return;
            };
            self.valid &= p.cookie.0 == (self.input[1] | (self.input[2] << 32));
            (p, self.input[3])
        } else {
            let cookie = if self.queue.front() == Some(&Injection::Duplicate) {
                self.queue.pop_front();
                Id(self.next - 1)
            } else {
                Id(self.next)
            };
            self.next += 1;
            (
                Partial {
                    lend: op == 0x72,
                    size: self.input[1] as u32,
                    data: vec![],
                    cookie,
                },
                self.input[2],
            )
        };
        let mut data = [0u8; 4096];
        if n == 0 || n > 4096 || n % 16 != 0 {
            self.valid = false;
            self.fail(-2);
            return;
        }
        cx.read(tx, &mut data[..n as usize]);
        pending.data.extend_from_slice(&data[..n as usize]);
        let offset = pending.data.len();
        let [lo, hi, _] = pending.cookie.args(0);
        if offset < pending.size as usize {
            if self.queue.front() == Some(&Injection::Early) {
                self.queue.pop_front();
                return;
            }
            self.output[0] = u64::from(Op::FragRx.id().raw());
            self.output[1] = u64::from(lo);
            self.output[2] = u64::from(hi);
            self.output[3] = offset as u64;
            match self.queue.front() {
                Some(Injection::Offset) => {
                    self.output[3] += 16;
                    self.queue.pop_front();
                }
                Some(Injection::Cookie) if op == 0x7b => {
                    self.output[2] ^= 1;
                    self.queue.pop_front();
                }
                _ => {}
            }
            self.partial = Some(pending);
        } else if let Some(g) = self.decode(&pending) {
            self.grants.insert(pending.cookie.0, g);
            self.output[2] = u64::from(lo);
            self.output[3] = u64::from(hi);
        } else {
            self.valid = false;
            self.fail(-2);
        }
    }
    fn ffa(&mut self, cx: &Ctx) {
        if let Some(&Injection::Ffa(code)) = self.queue.front() {
            self.queue.pop_front();
            self.partial = None;
            self.fail(code);
            return;
        }
        self.output[0] = u64::from(Op::Success.id().raw());
        let [op, x1, x2, x3, ..] = self.input;
        match op {
            0x8400_0063 => {
                self.valid &= x1 == 0x1_0000;
                self.output[0] = u64::from(self.cfg.ffa_version);
            }
            0x8400_0064 => self.valid &= x1 == 0x8400_0073,
            0x8400_0069 => self.output[2] = u64::from(self.cfg.local),
            0xc400_0066 => {
                self.valid &=
                    x1 != x2 && (x1 | x2).is_multiple_of(4096) && x3 == 1 && self.mailbox.is_none();
                self.mailbox = Some((BusAddr(x1), BusAddr(x2)));
            }
            0x8400_0067 => {
                self.valid &= self.grants.is_empty() && self.mailbox.take().is_some();
            }
            0x8400_0072 | 0x8400_0073 | 0x8400_007b => self.fragment(cx, op as u16),
            0x8400_0077 => {
                if self.grants.remove(&(x1 | (x2 << 32))).is_none() {
                    self.fail(-2);
                }
            }
            _ => self.fail(-1),
        }
    }
}
impl DwordRegs for Model {
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o != ENTER.offset {
            return;
        }
        self.valid &= self.input[0] == u64::from(v) && self.input[4..] == [0; 4];
        self.frames.push(self.input);
        self.output = [0; 8];
        match v >> 24 {
            0x84 | 0xc4 => self.ffa(cx),
            0xbc => self.fast(v as u16),
            0x32 | 0x33 | 0x3c => self.standard(cx),
            _ => self.output[0] = u64::MAX,
        }
    }
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        u32::from(o == COMPLETE.offset)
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
        false
    }
}
