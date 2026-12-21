//! Independent model of the CSIS_CORE IRQ tree, terminal handshakes and
//! row DMA. The image channel registers decode native RAW10 WDMA.
//! The synthetic aperture at `0x8000` and above is a test stimulus
//! for caller-supplied programs on the remaining paths.
mod image;
use core::time::Duration;
use google_lwis::{
    Block, Entry, Guard, Register, Width as Native,
    zuma::capture::{Pointer, Port},
};
use hw::{BusAddr, DmaBuffer, Instant, time::us};
use sim::{Ctx, Device, Presence, Width};

/// Whole model aperture.
pub const SIZE: usize = 0x9000;
const ID: usize = 0x8410;
const MAGIC: u32 = 0x4353_4953;
const ARM: usize = 0x8400;
const ABORT: usize = 0x8404;
const SUMMARY: usize = 0x8c;
const EBUF: usize = 0x110;
const PATHS: usize = 30;

fn profile(port: Port) -> usize {
    0x8000 + 32 * usize::from(port.index())
}
fn reg(offset: usize) -> Register {
    Register::dword(0, offset)
}
/// Dedicated mapping with an identity guard.
#[must_use]
pub fn block<M>(m: M) -> Block<M> {
    Block::new(
        m,
        SIZE,
        Native::W32,
        Guard::Probe {
            offset: ID,
            mask: u64::from(u32::MAX),
            expected: u64::from(MAGIC),
        },
    )
}
/// Synthetic model pointer.
#[must_use]
pub fn pointer(port: Port) -> Pointer {
    Pointer {
        low: reg(profile(port)),
        high: Some(reg(profile(port) + 4)),
        shift: 0,
    }
}
/// Synthetic packing registers. Row bytes exclude padding.
#[must_use]
pub fn format(port: Port, row_bytes: u32, stride: u32, rows: u32) -> [Entry<'static>; 3] {
    let word = |off, n| Entry::Write(reg(profile(port) + off), u64::from(n));
    [word(8, row_bytes), word(12, stride), word(16, rows)]
}
/// Issue a one-shot group command.
#[must_use]
pub fn launch(mask: u32) -> Entry<'static> {
    Entry::Write(reg(ARM), u64::from(mask))
}
/// Abort every selected channel.
#[must_use]
pub fn abort(mask: u32) -> Entry<'static> {
    Entry::Write(reg(ABORT), u64::from(mask))
}

/// External events, in each bank's native bit positions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Edge {
    /// Abort status.
    Abort(u8),
    /// Processing status.
    Process(u8),
    /// Error status.
    Error(u16),
    /// Suppression status.
    Mute(u8),
}
/// Model fault or asynchronous interrupt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Inject a native leaf event.
    Edge(Port, Edge),
    /// Shared elastic buffer overrun.
    Full,
    /// Hold the next start after its shadow update.
    Stall,
    /// Hold the next frame end after data transfer.
    StallFrame,
    /// Hold abort between DMA and controller acknowledgement.
    StallAbort,
    /// Discard writes to one selected register.
    Stuck(usize),
    /// Resume normal behavior on subsequent commands.
    Recover,
}
/// Hardware delay per phase.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Capture or abort phase duration.
    pub delay: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self { delay: us(10) }
    }
}

#[derive(Debug, Clone, Copy)]
enum Phase {
    Image,
    Data,
    Frame,
    DmaAbort,
    DoneAbort,
}

#[derive(Default)]
struct Payload {
    width: usize,
    data: Vec<u8>,
}
impl Payload {
    fn rows<'a>(rows: impl IntoIterator<Item = &'a [u8]>) -> Self {
        let mut p = Self::default();
        for row in rows {
            if row.is_empty() || p.width != 0 && p.width != row.len() {
                return Self::default();
            }
            p.width = row.len();
            p.data.extend_from_slice(row);
        }
        p
    }
}
/// One register image, thirty channels and a shared DMA address space.
pub struct Core {
    presence: Presence,
    cfg: ModelConfig,
    words: Vec<u32>,
    mapped: crate::Apertures,
    paths: [Payload; PATHS],
    writers: image::Writers,
    armed: u32,
    next: Option<(Instant, Phase)>,
    stall: Option<Fault>,
}
impl Default for Core {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Core {
    /// Start with all interrupts masked.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut words = vec![0; SIZE / 4];
        words[ID / 4] = MAGIC;
        Self {
            presence: Presence::new(SIZE),
            cfg,
            words,
            mapped: crate::Apertures::default(),
            paths: core::array::from_fn(|_| Payload::default()),
            writers: image::Writers::default(),
            armed: 0,
            next: None,
            stall: None,
        }
    }
    /// Original timing configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Simulate physical disappearance.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.next = None;
    }
    /// Simulate resetting the hardware with mappings still in place.
    pub fn reset(&mut self) {
        self.words.fill(0);
        self.set(ID, MAGIC);
        self.writers = image::Writers::default();
        self.armed = 0;
        self.next = None;
        self.stall = None;
    }
    /// Register a DMA mapping before giving it to the driver.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        self.mapped.insert(d.bus_addr(), d.len());
    }
    /// Register an already enrolled buffer span.
    pub fn map_span(&mut self, span: google_lwis::Span) {
        self.mapped.insert(span.address(), span.bytes());
    }
    /// Remove one aperture after an idle stop. Refuse removal while
    /// a capture or abort is outstanding.
    pub fn unmap(&mut self, d: &impl DmaBuffer) -> bool {
        if self.armed != 0 || self.next.is_some() || !self.images_stopped() {
            return false;
        }
        self.mapped.remove(d)
    }
    /// Inspect a register word.
    #[must_use]
    pub fn word(&self, offset: usize) -> u32 {
        self.words[offset / 4]
    }
    /// Supply the expected packed frame as a sequence of packet payloads.
    /// A zero-length or unequal row is reported as a size error.
    pub fn queue<'a>(&mut self, port: Port, rows: impl IntoIterator<Item = &'a [u8]>) {
        self.paths[usize::from(port.index())] = Payload::rows(rows);
    }
    /// Packed rows seen by a replay path.
    #[must_use]
    pub fn payload(&self, port: Port) -> &[u8] {
        &self.paths[usize::from(port.index())].data
    }
    fn set(&mut self, offset: usize, value: u32) {
        self.words[offset / 4] = value;
    }
    fn latch(&mut self, source: usize, value: u32) {
        let old = self.word(source);
        self.set(source, old | value);
        let overflow = source + 4;
        self.set(overflow, self.word(overflow) | (old & value));
    }
    fn raise(&mut self, index: usize, edge: Edge) {
        let reader = index >= 28;
        let (off, bits) = match edge {
            Edge::Abort(v) => (if reader { 0x30 } else { 4 }, u32::from(v)),
            Edge::Process(v) => (if reader { 0x4c } else { 0x24 }, u32::from(v)),
            Edge::Error(v) => (if reader { 0x60 } else { 0x38 }, u32::from(v)),
            Edge::Mute(v) if !reader => (0x4c, u32::from(v)),
            Edge::Mute(_) => return,
        };
        let source = (index + 1) * 0x400 + off;
        self.latch(source, bits);
        if bits & self.word(source + 12) != 0 {
            self.set(SUMMARY, self.word(SUMMARY) | (1 << index));
        }
    }
    /// Raise hardware events or hold the next command.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Edge(port, edge) => self.raise(usize::from(port.index()), edge),
            Fault::Full => self.latch(EBUF, 1),
            Fault::Recover => self.stall = None,
            _ => self.stall = Some(f),
        }
    }
    fn each(&mut self, mut run: impl FnMut(&mut Self, usize)) {
        let mut mask = self.armed;
        while mask != 0 {
            let index = mask.trailing_zeros() as usize;
            run(self, index);
            mask &= mask - 1;
        }
    }
    fn command(&mut self, cx: &mut Ctx, mask: u32, abort: bool) {
        self.armed = mask & 0x3fff_ffff;
        self.each(|d, i| {
            d.raise(
                i,
                if abort {
                    Edge::Abort(4)
                } else {
                    Edge::Process(if i < 28 { 8 } else { 1 })
                },
            );
        });
        if self.stall != Some(Fault::Stall) || abort {
            let at = cx.now() + self.cfg.delay;
            self.next = Some((at, if abort { Phase::DmaAbort } else { Phase::Data }));
            cx.wake_at(at);
        }
    }
    fn transfer(&mut self, cx: &mut Ctx, i: usize) -> bool {
        let off = 0x8000 + i * 32;
        let addr = u64::from(self.word(off)) | u64::from(self.word(off + 4)) << 32;
        let width = self.word(off + 8) as usize;
        let stride = self.word(off + 12) as usize;
        let rows = self.word(off + 16) as usize;
        if rows == 0
            || width == 0
            || width > stride
            || !self.mapped.contains(addr, stride as u64 * rows as u64)
        {
            self.raise(i, Edge::Error(if i < 28 { 1 << 5 } else { 1 }));
            return false;
        }
        let p = &mut self.paths[i];
        if i < 28 {
            if p.width != width || p.data.len() != width * rows {
                self.raise(i, Edge::Error(1 << 2));
                return false;
            }
            for (j, row) in p.data.chunks_exact(width).enumerate() {
                if cx
                    .try_write(BusAddr(addr + (j * stride) as u64), row)
                    .is_err()
                {
                    self.raise(i, Edge::Error(1 << 5));
                    return false;
                }
            }
            self.raise(i, Edge::Process(1));
            for _ in 0..rows {
                self.raise(i, Edge::Process(4));
            }
            self.raise(i, Edge::Process(0x12));
        } else {
            p.data.resize(width * rows, 0);
            for (j, row) in p.data.chunks_exact_mut(width).enumerate() {
                if cx
                    .try_read(BusAddr(addr + (j * stride) as u64), row)
                    .is_err()
                {
                    self.raise(i, Edge::Error(1));
                    return false;
                }
            }
            self.raise(i, Edge::Process(2));
        }
        true
    }
    fn advance(&mut self, cx: &mut Ctx, phase: Phase) -> Option<Phase> {
        match phase {
            Phase::Image => {
                self.receive_images(cx);
                None
            }
            Phase::Data => {
                self.each(|d, i| {
                    if !d.transfer(cx, i) {
                        d.armed &= !(1 << i);
                    }
                });
                (self.stall != Some(Fault::StallFrame)).then_some(Phase::Frame)
            }
            Phase::Frame => {
                self.each(|d, i| d.raise(i, Edge::Process(if i < 28 { 0x20 } else { 4 })));
                self.armed = 0;
                None
            }
            Phase::DmaAbort => {
                self.each(|d, i| d.raise(i, Edge::Abort(2)));
                (self.stall != Some(Fault::StallAbort)).then_some(Phase::DoneAbort)
            }
            Phase::DoneAbort => {
                self.each(|d, i| d.raise(i, Edge::Abort(1)));
                self.armed = 0;
                None
            }
        }
    }
}

fn w1c(off: usize) -> bool {
    match off {
        SUMMARY | EBUF | 0x114 => true,
        0x400..0x7400 => matches!(off % 0x400, 4 | 8 | 0x24 | 0x28 | 0x38 | 0x3c | 0x4c | 0x50),
        0x7400..0x7c00 => matches!(off % 0x400, 0x30 | 0x34 | 0x4c | 0x50 | 0x60 | 0x64),
        _ => false,
    }
}

impl Device for Core {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, w) {
            return v;
        }
        assert_eq!(w, Width::W32);
        sim::catch_up(self, cx);
        u64::from(self.word(off))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, value: u64) {
        if !self.presence.accepts(off, w) || self.stall == Some(Fault::Stuck(off)) {
            return;
        }
        assert_eq!(w, Width::W32);
        sim::catch_up(self, cx);
        let v = value as u32;
        match off {
            ARM | ABORT => self.command(cx, v, off == ABORT),
            ID => {}
            _ if w1c(off) => self.set(off, self.word(off) & !v),
            _ => {
                self.set(off, v);
                self.image_write(off, v);
            }
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.next.is_none() && self.images_pending() {
            self.next = Some((cx.now() + self.cfg.delay, Phase::Image));
        }
        while let Some((at, phase)) = self.next {
            if at > cx.now() {
                return Some(at);
            }
            self.next = self.advance(cx, phase).map(|p| (at + self.cfg.delay, p));
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && ((self.word(SUMMARY) & self.word(SUMMARY + 8)) != 0
                || (self.word(EBUF) & self.word(EBUF + 12)) != 0)
    }
}
