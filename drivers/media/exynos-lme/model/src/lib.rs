//! Samsung LME 2.1 register and DMA model. Captures one COREX set,
//! validates client configuration and executes a bounded integer-pixel
//! reference search over actual luma images on the simulated bus.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod motion;
mod surface;
use blit_model::Mappings;
use core::time::Duration;
use exynos_lme::{Events, Resources, Vote, regs as r};
use hw::{Diag, DmaBuffer, Instant, Kind, Reg, Sleep, time::us, wait};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// One direct aperture preceded by all four COREX sets.
pub const SIZE: usize = 0xa000;
/// Independent silicon, timing and rendering controls.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// IP version register.
    pub version: u32,
    /// Frame counter restored by software reset.
    pub counter: u32,
    /// Duration of software reset.
    pub reset: Duration,
    /// Duration of the initial COREX snapshot.
    pub copy: Duration,
    /// Time from dispatch to frame end.
    pub frame: Duration,
    /// Maximum search radius in the model, in pixels, capped at 32.
    pub radius: u8,
    /// Maximum luma pixels per image.
    pub limit: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::IP,
            counter: 0,
            reset: us(4),
            copy: us(3),
            frame: us(60),
            radius: 4,
            limit: 1024 * 768,
        }
    }
}
/// Failure in an independently decoded operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Invalid dimensions or work limit exceeded.
    Size,
    /// Inconsistent processing or queue controls.
    Control,
    /// Invalid client programming or DMA footprint.
    Mapping,
}
type Result<T> = core::result::Result<T, Error>;
impl From<blit_model::Error> for Error {
    fn from(_: blit_model::Error) -> Self {
        Self::Mapping
    }
}
/// Model faults and injected events.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Hold the next software reset.
    Reset(bool),
    /// Hold the register-copy engine busy.
    Corex(bool),
    /// Suppress the live idle indication.
    Busy(bool),
    /// Keep a frame in progress until reset.
    Stall(bool),
    /// Discard a register's writes.
    Ignore(Reg<u32>),
    /// Latch events immediately.
    Raise(Events),
    /// Additional events simultaneous with the next frame end.
    Completion(Events),
    /// Override the next reported frame count.
    Counter(u32),
    /// Substitute an active set on the next completion.
    Bank(u8),
    /// Clear injected conditions and let pending operations finish.
    Clear,
}
#[derive(Default)]
struct Faults {
    reset: bool,
    corex: bool,
    busy: bool,
    stall: bool,
    ignore: Option<Reg<u32>>,
    events: Events,
    count: Option<u32>,
    bank: Option<u8>,
}
/// Model of the live register file, four shadow sets and motion clients.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    maps: Mappings,
    faults: Faults,
    reset: Option<Instant>,
    copy: Option<Instant>,
    frame: Option<Instant>,
    error: Option<Error>,
    rotation: usize,
    completed: u64,
}
impl Model {
    /// New device with empty address mappings.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            maps: Mappings::default(),
            faults: Faults::default(),
            reset: None,
            copy: None,
            frame: None,
            error: None,
            rotation: 0,
            completed: 0,
        };
        m.restore();
        m
    }
    /// Model settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Register buffers from this simulator's address space.
    pub fn map(&mut self, buffers: &[impl DmaBuffer]) -> blit_model::Result<()> {
        for b in buffers {
            self.maps.map(b)?;
        }
        Ok(())
    }
    /// Apply a fault or raise status.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Reset(v) => self.faults.reset = v,
            Fault::Corex(v) => self.faults.corex = v,
            Fault::Busy(v) => self.faults.busy = v,
            Fault::Stall(v) => self.faults.stall = v,
            Fault::Ignore(reg) => self.faults.ignore = Some(reg),
            Fault::Raise(bits) => self.raise(bits),
            Fault::Completion(bits) => self.faults.events = bits,
            Fault::Counter(count) => self.faults.count = Some(count),
            Fault::Bank(bank) => self.faults.bank = Some(bank),
            Fault::Clear => self.faults = Faults::default(),
        }
    }
    /// Disable register access and DMA progression.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Count of completed frames including failed computations.
    #[must_use]
    pub const fn completed(&self) -> u64 {
        self.completed
    }
    /// Most recent decoded processing failure.
    #[must_use]
    pub const fn error(&self) -> Option<Error> {
        self.error
    }
    /// Inspect an aligned shadow or live register.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        if reg == r::IDLE && self.faults.busy {
            return 0;
        }
        if reg == r::INT_STATUS {
            return self.word(r::INT_RAW) & self.word(r::INT_ENABLE);
        }
        self.regs.get(reg.offset / 4).copied().unwrap_or(u32::MAX)
    }
    fn put(&mut self, reg: Reg<u32>, v: u32) {
        self.regs[reg.offset / 4] = v;
    }
    fn raise(&mut self, events: Events) {
        self.put(r::INT_RAW, self.word(r::INT_RAW) | u32::from(events.0));
    }
    fn restore(&mut self) {
        self.regs.fill(0);
        self.put(r::VERSION, self.cfg.version);
        self.put(r::IDLE, 1);
        self.put(r::COUNTER, self.cfg.counter);
        self.copy = None;
        self.reset = None;
        self.frame = None;
        self.error = None;
        self.rotation = 0;
    }
    fn capture(&mut self) {
        // Only configuration fields transfer. Live queue and status
        // words are unaffected by copies in either direction.
        for set in 0..4 {
            self.transfer(set, true);
        }
        self.put(r::COPY, 0);
        self.put(r::BUSY, 0);
        self.copy = None;
    }
    fn transfer(&mut self, index: usize, capture: bool) {
        for (start, end) in [
            (0x2c, 0x30),
            (0x9c, 0xa0),
            (0x100, 0x12c),
            (0x200, 0x218),
            (0x400, 0xf00),
            (0xf00, 0xf04),
            (0xf08, 0xf0c),
            (0x1000, 0x1004),
            (0x1008, 0x100c),
        ] {
            let shadow = index * r::BANK;
            let (src, dst) = if capture {
                (r::DIRECT, shadow)
            } else {
                (shadow, r::DIRECT)
            };
            self.regs
                .copy_within((src + start) / 4..(src + end) / 4, (dst + start) / 4);
        }
    }
    fn submit(&mut self, cx: &mut Ctx, set: u32) {
        if set > 3
            || self.frame.is_some()
            || self.reset.is_some()
            || self.copy.is_some()
            || self.word(r::COREX_ENABLE) != 1
            || self.word(r::MULTISET) != 1
            || self.word(r::PROCESSING) != 1
            || self.word(r::UPDATE_TYPE) != 1
            || self.word(r::SCHEDULER) != 0
        {
            self.raise(Events::COREX_ERROR);
            return;
        }
        self.transfer(set as usize, false);
        self.put(r::IDLE, 0);
        self.put(r::ACTIVE, set);
        self.put(r::COUNTER, self.word(r::COUNTER).wrapping_add(1));
        self.raise(Events::START | Events::COPY0);
        let at = cx.now() + self.cfg.frame;
        self.frame = Some(at);
        cx.wake_at(at);
    }
    fn finish(&mut self, cx: &mut Ctx) {
        self.frame = None;
        let mut events = core::mem::take(&mut self.faults.events) | Events::END;
        self.error = self.process(cx).err();
        events |= match self.error {
            None => Events::MOTION | Events::PRE_END,
            Some(Error::Mapping) => Events::DMA,
            Some(Error::Control) => Events::CONTROL,
            Some(Error::Size) => Events::CORRUPT,
        };
        if let Some(count) = self.faults.count.take() {
            self.put(r::COUNTER, count);
        }
        if let Some(bank) = self.faults.bank.take() {
            self.put(r::ACTIVE, u32::from(bank));
        }
        self.put(r::IDLE, 1);
        self.completed += 1;
        self.raise(events);
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.word(Reg::new(off))
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let reg = Reg::new(off);
        if self.faults.ignore == Some(reg) {
            return;
        }
        if reg == r::INT_CLEAR {
            self.put(r::INT_RAW, self.word(r::INT_RAW) & !v);
        } else if reg == r::DOORBELL {
            self.submit(cx, v);
        } else if reg == r::RESET && v == 1 {
            self.put(r::RESET, 1);
            self.put(r::IDLE, 0);
            self.copy = None;
            self.frame = None;
            let at = cx.now() + self.cfg.reset;
            self.reset = Some(at);
            cx.wake_at(at);
        } else if reg == r::COPY && v == 1 {
            self.put(r::COPY, 1);
            self.put(r::BUSY, 1);
            let at = cx.now() + self.cfg.copy;
            self.copy = Some(at);
            cx.wake_at(at);
        } else if reg == r::ROTATION_RESET {
            self.rotation = 0;
        } else {
            self.put(reg, v);
        }
    }
}
impl Device for Model {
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
        if let Some(at) = self.reset {
            if self.faults.reset {
                return None;
            }
            if cx.now() < at {
                return Some(at);
            }
            self.restore();
        }
        if let Some(at) = self.copy {
            if self.faults.corex {
                return None;
            }
            if cx.now() < at {
                return Some(at);
            }
            self.capture();
        }
        if let Some(at) = self.frame {
            if self.faults.stall {
                return None;
            }
            if cx.now() < at {
                return Some(at);
            }
            self.finish(cx);
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.word(r::INT_STATUS) != 0
    }
}

/// Synthetic register and DMA grant provider.
#[derive(Debug, Default)]
pub struct Power {
    /// Most recent applied request, including interrupted transitions.
    pub vote: Vote,
    /// Full request history.
    pub requests: Vec<Vote>,
    /// Acknowledgement latency.
    pub delay: Duration,
    /// Fail the next matching transition after applying it.
    pub fail: Option<(Vote, Kind)>,
}
impl Resources for Power {
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        vote: Vote,
    ) -> core::result::Result<(), Kind> {
        self.vote = vote;
        self.requests.push(vote);
        wait::delay(h, self.delay).await;
        if let Some((v, e)) = self.fail
            && v == vote
        {
            self.fail = None;
            return Err(e);
        }
        Ok(())
    }
}
