//! ICP model: registers of the handshake, the three queues and a firmware
//! that answers the commands which Linux sends.
//!
//! What a frame does is made up. The payload of a frame command starts
//! with source address, target address and length, and the "pipeline"
//! inverts the bytes. Real frame commands are an interface between
//! firmware and user space that no open source describes.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use hw::{BusAddr, Instant, time::us};
use qcom_icp::{Core, queue::Queue, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Offset of the watchdog window, as between the windows of the phone.
pub const WATCHDOG: usize = 0x3000;
/// Bytes of both windows.
pub const SIZE: usize = 0x4000;
/// Firmware version that the model reports.
pub const VERSION: u32 = 0x0201_0007;

/// Timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Answer to the register handshake.
    pub handshake: Duration,
    /// Time per command.
    pub command: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            handshake: us(200),
            command: us(30),
        }
    }
}
/// Misbehavior.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Answer the handshake with this value. Zero stays silent.
    Handshake(u32),
    /// Fail the initialization with this code.
    Init(u32),
    /// Refuse sessions by a zero handle.
    Refuse,
    /// Stop taking commands.
    Hang,
    /// Hold frames until an abort.
    Hold,
    /// Lose the frames of an abort instead of returning them.
    Forget,
    /// Fail every frame with this code.
    Frame(u32),
    /// Corrupt the write index of the message queue.
    Index,
    /// Send a packet of three bytes.
    Runt,
}
#[derive(Debug, Clone, Copy)]
struct Held {
    handle: u32,
    tokens: [u32; 4],
}

/// ICP with its firmware.
pub struct IcpModel {
    core: Core,
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    faults: Vec<Fault>,
    read: u32,
    write: [u32; 2],
    due: Option<Instant>,
    handshake: Option<Instant>,
    held: Vec<Held>,
    handles: Vec<u32>,
    next: u32,
    /// Property commands as received, without the size and type.
    pub properties: Vec<Vec<u32>>,
    /// Types of all commands in order.
    pub commands: Vec<u32>,
    /// Frames processed.
    pub frames: u32,
}
impl IcpModel {
    /// Firmware that waits for the host.
    #[must_use]
    pub fn new(core: Core, cfg: ModelConfig) -> Self {
        Self {
            core,
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            faults: Vec::new(),
            read: 0,
            write: [0; 2],
            due: None,
            handshake: None,
            held: Vec::new(),
            handles: Vec::new(),
            next: 0x40,
            properties: Vec::new(),
            commands: Vec::new(),
            frames: 0,
        }
    }
    /// Restart the firmware, as a shutdown and boot by the secure world.
    pub fn restart(&mut self) {
        *self = Self {
            faults: Vec::new(),
            presence: core::mem::replace(&mut self.presence, Presence::new(SIZE)),
            ..Self::new(self.core, self.cfg)
        };
    }
    /// Lose the registers but not the memory, as a power collapse.
    pub fn collapse(&mut self) {
        self.regs.fill(0);
    }
    /// Add a misbehavior.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Behave again.
    pub fn repair(&mut self) {
        self.faults.clear();
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// A register.
    #[must_use]
    pub fn word(&self, offset: usize) -> u32 {
        self.regs[offset / 4]
    }
    /// Live firmware handles.
    #[must_use]
    pub fn sessions(&self) -> usize {
        self.handles.len()
    }
    /// Let the watchdog bite.
    pub fn bite(&mut self) {
        self.regs[r::IRQ_STATUS.offset / 4] |= r::BITE;
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn code(&self, pick: impl Fn(&Fault) -> Option<u32>) -> Option<u32> {
        self.faults.iter().find_map(pick)
    }
    /// Bus address in the shared memory by its offset in the driver.
    fn shared(&self, offset: usize) -> BusAddr {
        let table = self.regs[r::GENERAL.at(r::TABLE, 4).offset / 4];
        BusAddr(u64::from(table) + offset as u64 - qcom_icp::queue::TABLE as u64)
    }
    /// Ring data address from the queue header, as the firmware sees it.
    fn ring(&self, cx: &mut Ctx, q: Queue, index: u32) -> BusAddr {
        assert_eq!(load(cx, self.shared(q.field(3))), q.words());
        let start = load(cx, self.shared(q.field(1)));
        BusAddr(u64::from(start + 4 * index))
    }
    /// Append a message. Raises the interrupt for the message queue.
    /// The size word is written as given, for malformed packets.
    pub fn post(&mut self, cx: &mut Ctx, q: Queue, words: &[u32]) {
        let slot = usize::from(q == Queue::Log);
        for w in words {
            let at = self.ring(cx, q, self.write[slot]);
            store(cx, at, *w);
            self.write[slot] = (self.write[slot] + 1) % q.words();
        }
        let index = if self.has(Fault::Index) {
            q.words()
        } else {
            self.write[slot]
        };
        store(cx, self.shared(q.write_index()), index);
        if q == Queue::Message {
            self.regs[r::IRQ_STATUS.offset / 4] |= r::MESSAGE;
        }
    }
    /// Send a message with its size in front.
    pub fn send(&mut self, cx: &mut Ctx, kind: u32, body: &[u32]) {
        let mut words = vec![4 * (body.len() as u32 + 2), kind];
        words.extend_from_slice(body);
        if self.has(Fault::Runt) {
            words[0] = 3;
        }
        self.post(cx, Queue::Message, &words);
    }
    /// Append a log line.
    pub fn say(&mut self, cx: &mut Ctx, stamp: u64, text: &str) {
        let mut bytes = text.as_bytes().to_vec();
        bytes.resize(bytes.len().next_multiple_of(4), 0);
        let mut words = vec![
            24 + bytes.len() as u32,
            0x2_0003,
            2,
            text.len() as u32,
            (stamp >> 32) as u32,
            stamp as u32,
        ];
        words.extend(
            bytes
                .as_chunks::<4>()
                .0
                .iter()
                .map(|c| u32::from_le_bytes(*c)),
        );
        self.post(cx, Queue::Log, &words);
    }
    const fn domain(&self) -> u32 {
        match self.core {
            Core::Ipe => 1 << 24,
            Core::Ofe => 4 << 24,
        }
    }
    fn acknowledge(
        &mut self,
        cx: &mut Ctx,
        kind: u32,
        opcode: u32,
        tokens: [u32; 4],
        status: u32,
        results: &[u32],
    ) {
        let mut body = vec![opcode];
        body.extend(tokens);
        body.push(status);
        body.extend_from_slice(results);
        self.send(cx, self.domain() | 0x2_0000 | kind, &body);
    }
    fn frame(&mut self, cx: &mut Ctx, command: BusAddr) -> bool {
        let mut word = |n: u64| load(cx, BusAddr(command.0 + 4 * n));
        let (source, target, len) = (word(0), word(1), word(2));
        let mut data = vec![0; len as usize];
        let good = cx.try_read(BusAddr(source.into()), &mut data).is_ok();
        for b in &mut data {
            *b = !*b;
        }
        self.frames += 1;
        good && cx.try_write(BusAddr(target.into()), &data).is_ok()
    }
    fn execute(&mut self, cx: &mut Ctx, p: &[u32]) {
        self.commands.push(p[1]);
        let session = self.domain() | 0x1_0000;
        match p[1] {
            0x1_0001 => {
                let code = self.code(|f| match f {
                    Fault::Init(c) => Some(*c),
                    _ => None,
                });
                self.send(cx, 0x2_0001, &[code.unwrap_or(0), 0, 0]);
            }
            0x1_0002 => self.send(cx, 0x2_0002, &[]),
            0x1_0003 => {
                assert_eq!(p[2], 1, "one property");
                self.properties.push(p[3..].to_vec());
            }
            0x1_0005 => self.send(cx, 0x2_0006, &p[2..4]),
            k if k == session | 8 => {
                assert_eq!(p.len(), 7);
                let handle = if self.has(Fault::Refuse) {
                    0
                } else {
                    self.next += 1;
                    self.handles.push(self.next);
                    self.next
                };
                let body = [0, handle, p[3], p[4], p[5], p[6]];
                self.send(cx, self.domain() | 0x2_0008, &body);
            }
            k if k == session | 0xa || k == session | 0xe => {
                self.device(cx, p, p[1] & 0xff);
            }
            k => panic!("unknown command {k:#x}"),
        }
    }
    fn device(&mut self, cx: &mut Ctx, p: &[u32], kind: u32) {
        let tokens = [p[3], p[4], p[5], p[6]];
        let handle = p[8];
        assert_eq!(p[7], 1, "one handle");
        assert!(self.handles.contains(&handle), "unknown handle {handle}");
        let first = match self.core {
            Core::Ipe => 5,
            Core::Ofe => 1,
        };
        match (kind, p[2]) {
            (0xe, op) if op == first => {
                assert_eq!(p.len(), 10);
                load(cx, BusAddr(p[9].into()));
                self.acknowledge(cx, kind, op, tokens, 0, &[0, 0x5000, 0, 0]);
            }
            (0xe, op) if op == first + 1 => {
                assert_eq!(p.len(), 10);
                if self.has(Fault::Hold) || self.has(Fault::Forget) {
                    self.held.push(Held { handle, tokens });
                    return;
                }
                let code = self.code(|f| match f {
                    Fault::Frame(c) => Some(*c),
                    _ => None,
                });
                let good = self.frame(cx, BusAddr(p[9].into()));
                let status = code.unwrap_or(0);
                let results = [u32::from(!good), 0x7000];
                self.acknowledge(cx, kind, op, tokens, status, &results);
            }
            (0xa, op) if op == first + 2 => {
                assert_eq!(p.len(), 13);
                let held = core::mem::take(&mut self.held);
                for h in held {
                    if h.handle != handle {
                        self.held.push(h);
                    } else if !self.has(Fault::Forget) {
                        self.acknowledge(cx, 0xe, first + 1, h.tokens, 10, &[]);
                    }
                }
                self.acknowledge(cx, kind, op, tokens, 0, &[0]);
            }
            (0xa, op) if op == first + 3 => {
                assert_eq!(p.len(), 11);
                self.handles.retain(|h| *h != handle);
                self.acknowledge(cx, kind, op, tokens, 0, &[0]);
            }
            (0xa, op @ (0xe | 0xf)) if self.core == Core::Ipe => {
                assert_eq!(p.len(), 12 + 2 * p[11] as usize);
                self.acknowledge(cx, kind, op, tokens, 0, &[0]);
            }
            (kind, op) => panic!("unknown session command {kind:#x} {op:#x}"),
        }
    }
    /// Take one command from the queue.
    fn step(&mut self, cx: &mut Ctx) -> bool {
        let q = Queue::Command;
        let write = load(cx, self.shared(q.write_index()));
        if write == self.read {
            return false;
        }
        let at = self.ring(cx, q, self.read);
        let words = load(cx, at) / 4;
        let packet: Vec<u32> = (0..words)
            .map(|n| {
                let at = self.ring(cx, q, (self.read + n) % q.words());
                load(cx, at)
            })
            .collect();
        self.read = (self.read + words) % q.words();
        store(cx, self.shared(q.read_index()), self.read);
        self.execute(cx, &packet);
        true
    }
    fn schedule(&mut self, cx: &mut Ctx) {
        let at = cx.now() + self.cfg.command;
        self.due = Some(at);
        cx.wake_at(at);
    }
}
impl DwordRegs for IcpModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off == r::IRQ_STATUS.offset {
            return;
        }
        self.regs[off / 4] = v;
        if off == r::IRQ_COMMAND.offset && v & 2 != 0 {
            let clear = self.regs[r::IRQ_CLEAR.offset / 4];
            self.regs[r::IRQ_STATUS.offset / 4] &= !clear;
        } else if off == r::GENERAL.at(r::REQUEST, 4).offset && v == 1 {
            let at = cx.now() + self.cfg.handshake;
            self.handshake = Some(at);
            cx.wake_at(at);
        } else if off == r::DOORBELL.offset && self.due.is_none() && !self.has(Fault::Hang) {
            self.schedule(cx);
        }
    }
}
impl Device for IcpModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if self.handshake.is_some_and(|at| at <= cx.now()) {
            self.handshake = None;
            let answer = self.code(|f| match f {
                Fault::Handshake(v) => Some(*v),
                _ => None,
            });
            self.regs[r::GENERAL.at(r::RESPONSE, 4).offset / 4] = answer.unwrap_or(1);
            self.regs[r::GENERAL.at(r::FIRMWARE, 4).offset / 4] = VERSION;
        }
        if self.due.is_some_and(|at| at <= cx.now()) {
            self.due = None;
            if !self.has(Fault::Hang) && self.step(cx) {
                self.schedule(cx);
            }
        }
        [self.handshake, self.due].into_iter().flatten().min()
    }
    fn irq_asserted(&self) -> bool {
        let word = |reg: hw::Reg<u32>| self.regs[reg.offset / 4];
        self.presence.is_present() && word(r::IRQ_MASK) & word(r::IRQ_STATUS) != 0
    }
}
fn load(cx: &mut Ctx, at: BusAddr) -> u32 {
    let mut b = [0; 4];
    cx.try_read(at, &mut b).expect("firmware read");
    u32::from_le_bytes(b)
}
fn store(cx: &mut Ctx, at: BusAddr, v: u32) {
    cx.try_write(at, &v.to_le_bytes()).expect("firmware write");
}
