//! Google Bigwave register, interrupt and DMA model.
//!
//! Scripts describe accelerator reads, writes and result words. Register
//! capture, status transitions, timing, DMA checking and acknowledgement
//! operate independently of the host's workload compiler.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use google_bigwave::{Resources, Revision, Vote, regs as r};
use hw::{BusAddr, Diag, DmaBuffer, Instant, Kind, Reg, Sleep, time::us, wait};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::Registers;
use smccc_model::media::Service;
use std::collections::VecDeque;
use video::Direction;

/// Model-only monitor conduit, beyond the largest u16-sized word bank.
pub const MONITOR: usize = 0x4_0000;

/// Identity and execution timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Public status layout.
    pub revision: Revision,
    /// Product ID, synthetic by default.
    pub product: u32,
    /// Hardware codec mask.
    pub capabilities: u32,
    /// Implemented aperture in dwords.
    pub words: u16,
    /// Delay from enable to shared IRQ.
    pub frame: Duration,
    /// Residual AXI delay after the IRQ.
    pub drain: Duration,
    /// Per-transfer byte cap.
    pub maximum: usize,
    /// Require protection during each launch and completion.
    pub protected: bool,
    /// Scripted result for an authorized padding query.
    pub padding: Option<u32>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            revision: Revision::Wave,
            product: 0x5445_5354,
            capabilities: 0x20,
            words: 32,
            frame: us(90),
            drain: us(10),
            maximum: 4 << 20,
            protected: false,
            padding: None,
        }
    }
}

/// One DMA read from the pointer in an image register.
#[derive(Debug, Clone)]
pub struct Read {
    /// Dword index of an IOVA.
    pub word: u16,
    /// Additional byte offset.
    pub offset: u32,
    /// Number of bytes to collect.
    pub bytes: u32,
}

/// One DMA write to the pointer in an image register.
#[derive(Debug, Clone)]
pub struct Write {
    /// Dword index of an IOVA.
    pub word: u16,
    /// Additional byte offset.
    pub offset: u32,
    /// Payload.
    pub data: Vec<u8>,
}

/// Device operation performed by the next enable.
#[derive(Debug, Clone)]
pub struct Frame {
    /// Status bits asserted together with IRQ. Defaults to frame ready.
    pub status: u32,
    /// Input fetches.
    pub reads: Vec<Read>,
    /// Output payloads.
    pub writes: Vec<Write>,
    /// Result dwords starting at image index three, excluding AXI diagnostics.
    pub updates: Vec<(u16, u32)>,
}
impl Default for Frame {
    fn default() -> Self {
        Self {
            status: 16,
            reads: Vec::new(),
            writes: Vec::new(),
            updates: Vec::new(),
        }
    }
}

/// One job as observed by the device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Observed {
    /// Full register snapshot at enable.
    pub words: Vec<u32>,
    /// Active encode or decode path.
    pub direction: Direction,
    /// Bit-depth field.
    pub high_depth: bool,
    /// Sampled inputs at processing time.
    pub reads: Vec<Vec<u8>>,
}

/// Persistent faults and out-of-band register updates.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Leave enable asserted and never produce completion.
    Stall,
    /// Finish without delivering an interrupt.
    Mute,
    /// Keep AXI pending after a completion.
    Pending,
    /// Ignore disable requests.
    Refuse,
    /// Drop the direction or coding bits of the programmed status word.
    Control,
    /// Simulate a changed product during execution.
    Product(u32),
    /// Set inherited or previously latched status.
    Status(u32),
    /// Refuse or lose one IP ownership response.
    Protection(smccc_model::media::Fault),
    /// Clear persistent faults, restore the product and release a held drain.
    Clear,
}

#[derive(Default)]
struct Faults {
    stall: bool,
    mute: bool,
    pending: bool,
    refuse: bool,
    control: bool,
}

const RUN: u32 = 1;
const IRQ: u32 = 1 << 6;
const PENDING: u32 = 3 << 19;
const MODE: u32 = (3 << 21) | 2;
const INTERRUPTS: u32 = 31 << 2;

/// Register-level accelerator and frame worker.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    words: Vec<u32>,
    maps: Vec<(u64, u64)>,
    monitor: Service,
    query: Option<Registers>,
    padding: Option<Registers>,
    queries: Vec<Registers>,
    requests: Vec<Observed>,
    scripts: VecDeque<Frame>,
    current: Option<Frame>,
    frame_at: Option<Instant>,
    drain_at: Option<Instant>,
    faults: Faults,
    failure: Option<&'static str>,
}
impl Model {
    /// Empty bus and idle core.
    pub fn new(cfg: ModelConfig) -> Self {
        let count = usize::from(cfg.words).max(9);
        let mut words = vec![0; count];
        words[0] = cfg.product;
        words[1] = cfg.capabilities;
        Self {
            presence: Presence::new(usize::from(cfg.words) * 4),
            cfg,
            words,
            maps: Vec::new(),
            monitor: Service::new(13, None),
            query: None,
            padding: None,
            queries: Vec::new(),
            requests: Vec::new(),
            scripts: VecDeque::new(),
            current: None,
            frame_at: None,
            drain_at: None,
            faults: Faults::default(),
            failure: None,
        }
    }
    /// Model settings.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Disconnect all accesses and pending events.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Register a physically backed simulation mapping.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        let base = d.bus_addr().0;
        self.maps.push((base, base.saturating_add(d.len() as u64)));
    }
    /// Drop an entire simulation mapping.
    pub fn unmap(&mut self, d: &impl DmaBuffer) {
        self.maps.retain(|(a, _)| *a != d.bus_addr().0);
    }
    /// Script the next accelerator operation.
    pub fn enqueue(&mut self, frame: Frame) {
        self.scripts.push_back(frame);
    }
    /// Monitor calls and last observed hardware-side protection state.
    pub const fn monitor(&self) -> &Service {
        &self.monitor
    }
    /// Raw padding query requests.
    pub fn queries(&self) -> &[Registers] {
        &self.queries
    }
    /// Captured launches in order.
    pub fn requests(&self) -> &[Observed] {
        &self.requests
    }
    /// First violation of the simulated hardware protocol.
    pub const fn failure(&self) -> Option<&'static str> {
        self.failure
    }
    /// Inspect a public control or result field.
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.words.get(reg.offset / 4).copied().unwrap_or(u32::MAX)
    }
    /// Inject a device fault or stale status.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stall => self.faults.stall = true,
            Fault::Mute => self.faults.mute = true,
            Fault::Pending => self.faults.pending = true,
            Fault::Refuse => self.faults.refuse = true,
            Fault::Control => self.faults.control = true,
            Fault::Product(word) => self.words[0] = word,
            Fault::Status(stat) => self.words[2] = stat,
            Fault::Protection(fault) => self.monitor.inject(fault),
            Fault::Clear => {
                self.faults = Faults::default();
                self.words[0] = self.cfg.product;
                if self.current.is_none() && self.drain_at.is_none() {
                    self.words[2] &= !PENDING;
                }
            }
        }
    }
    fn reject(&mut self, why: &'static str) {
        self.failure.get_or_insert(why);
        self.words[2] = (self.words[2] & !(RUN | PENDING)) | IRQ | 8;
    }
    fn begin(&mut self, cx: &Ctx) {
        if self.monitor.engine() != self.cfg.protected {
            self.reject("incorrect engine protection during launch");
            return;
        }
        if self.current.is_some() || self.drain_at.is_some() {
            self.reject("enable before AXI idle");
            return;
        }
        let ocean = self.cfg.revision == Revision::Ocean;
        let direction = if ocean || self.words[2] & 2 != 0 {
            Direction::Decode
        } else {
            Direction::Encode
        };
        let high_depth = self.words[3] & (1 << if ocean { 17 } else { 21 }) != 0;
        self.requests.push(Observed {
            words: self.words.clone(),
            direction,
            high_depth,
            reads: Vec::new(),
        });
        self.current = Some(self.scripts.pop_front().unwrap_or_default());
        self.words[2] |= PENDING;
        if !self.faults.stall {
            self.frame_at = Some(cx.now() + self.cfg.frame);
        }
    }
    fn address(&self, word: u16, offset: u32, len: usize) -> Result<BusAddr, &'static str> {
        let base = *self
            .words
            .get(usize::from(word))
            .ok_or("bad DMA pointer register")?;
        let addr = u64::from(base) + u64::from(offset);
        if len == 0
            || len > self.cfg.maximum
            || addr + len as u64 > 1 << 32
            || !self
                .maps
                .iter()
                .any(|&(a, b)| a <= addr && addr + len as u64 <= b)
        {
            return Err("DMA outside mapping");
        }
        Ok(BusAddr(addr))
    }
    fn finish(&mut self, cx: &mut Ctx) -> Result<(), &'static str> {
        if self.monitor.engine() != self.cfg.protected {
            return Err("incorrect engine protection during completion");
        }
        let frame = self.current.take().ok_or("unmatched completion")?;
        for item in frame.reads {
            let addr = self.address(item.word, item.offset, item.bytes as usize)?;
            let mut data = vec![0; item.bytes as usize];
            cx.read(addr, &mut data);
            self.words[7] = addr.0 as u32;
            self.requests
                .last_mut()
                .ok_or("unmatched read")?
                .reads
                .push(data);
        }
        for item in frame.writes {
            let addr = self.address(item.word, item.offset, item.data.len())?;
            cx.write(addr, &item.data);
            self.words[8] = addr.0 as u32;
        }
        for (i, val) in frame.updates {
            if matches!(i, 0..=2 | 7 | 8) {
                return Err("script tried to change status or identity");
            }
            *self
                .words
                .get_mut(usize::from(i))
                .ok_or("result outside aperture")? = val;
        }
        let causes = if self.faults.mute {
            0
        } else {
            IRQ | frame.status
        };
        self.words[2] = (self.words[2] & !(RUN | INTERRUPTS)) | causes;
        if !self.faults.pending {
            if self.cfg.drain.is_zero() {
                self.words[2] &= !PENDING;
            } else {
                self.drain_at = Some(cx.now() + self.cfg.drain);
            }
        }
        Ok(())
    }
    fn control(&mut self, cx: &Ctx, mut word: u32) {
        let old = self.words[2];
        if old & IRQ != 0
            && word & IRQ == 0
            && (word & INTERRUPTS != 0 || self.cfg.revision != Revision::Ocean && word & MODE != 0)
        {
            self.reject("incomplete IRQ acknowledgement");
            return;
        }
        if self.faults.control {
            word &= !MODE;
        }
        if old & RUN != 0 && word & RUN == 0 {
            if self.faults.refuse {
                return;
            }
            self.current = None;
            self.frame_at = None;
            if !self.faults.pending {
                self.drain_at = None;
                word &= !PENDING;
                self.words[2] &= !PENDING;
            }
        }
        self.words[2] = word & !PENDING | self.words[2] & PENDING;
        if word & RUN != 0 && old & RUN == 0 {
            self.begin(cx);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.words[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, word: u32) {
        if off == r::BIGO_REG_STAT.offset {
            self.control(cx, word);
        } else if matches!(off, 0 | 4 | 28 | 32) {
            self.reject("read-only register write");
        } else if self.words[2] & (RUN | PENDING) != 0 {
            self.reject("register write during execution");
        } else {
            self.words[off / 4] = word;
        }
    }
}

impl smccc_model::Endpoint for Model {
    fn input(&mut self, r: Registers) {
        self.padding = None;
        self.query = None;
        if r[0] == 0x8200_211e {
            self.query = Some(r);
        } else {
            self.monitor.input(r);
        }
    }
    fn output(&self) -> Registers {
        self.padding.unwrap_or_else(|| self.monitor.output())
    }
}
impl Model {
    fn enter(&mut self, selector: u32) {
        let idle = self.current.is_none()
            && self.drain_at.is_none()
            && self.words[2] & (RUN | IRQ | PENDING) == 0;
        if let Some(frame) = self.query.take() {
            self.queries.push(frame);
            let mut reply = [0; 8];
            reply[0] = u64::from(u32::MAX);
            if let [0x8200_211e, base, offset, len @ 1..=0x7fff_ffff, 0, 0, 0, 0] = frame
                && selector == 0x8200_211e
                && idle
                && !self.monitor.engine()
                && self.cfg.protected
                && let Some(padding) = self.cfg.padding
                && let Some(end) = offset.checked_add(len)
                && self.maps.iter().any(|&(b, e)| b == base && end <= e - b)
            {
                reply[0] = 0;
                reply[1] = u64::from(padding);
            }
            self.padding = Some(reply);
        } else {
            self.monitor.enter(selector, idle);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if self.presence.is_present()
            && off == MONITOR + smccc_model::COMPLETE.offset
            && w == Width::W32
        {
            return u64::from(self.padding.is_some() || self.monitor.complete());
        }
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.is_present() && off == MONITOR && w == Width::W32 {
            self.enter(v as u32);
        } else if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if self.frame_at.is_some_and(|at| at <= cx.now()) {
            self.frame_at = None;
            if let Err(msg) = self.finish(cx) {
                self.reject(msg);
            }
        }
        if self.drain_at.is_some_and(|at| at <= cx.now()) {
            self.drain_at = None;
            self.words[2] &= !PENDING;
        }
        self.frame_at.or(self.drain_at)
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.words[2] & IRQ != 0
    }
}

/// Simulated external vote provider. Requests take effect immediately.
/// The acknowledgement can be delayed, failed or cancelled.
#[derive(Debug, Default)]
pub struct Power {
    /// Last applied vote.
    pub applied: Vote,
    /// Delay until a reply.
    pub latency: Duration,
    /// Return an error after applying the next request.
    pub failure: Option<Kind>,
    /// Accepted requests and timestamps.
    pub calls: Vec<(Instant, Vote)>,
}
impl Resources for Power {
    type Error = Kind;
    async fn set<H: Sleep + Diag + ?Sized>(&mut self, h: &H, vote: Vote) -> Result<(), Kind> {
        self.applied = vote;
        self.calls.push((h.now(), vote));
        let result = self.failure.take();
        wait::delay(h, self.latency).await;
        match result {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }
}
