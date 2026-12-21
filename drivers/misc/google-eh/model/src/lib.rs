//! Timed Emerald Hill FIFO and DCMD simulation on the DMA bus.
//! The byte codec is replaceable and independent of the controller.
#![forbid(unsafe_code)]
pub mod codec;
use codec::{Codec, Runs};
use core::time::Duration;
use google_eh::{
    Buffers, Config, DESCRIPTOR, PAGE,
    command::RESULT_BYTES,
    regs::{
        BUSY, CDESC_CTRL, CDESC_LOC, CDESC_RDIDX, CDESC_WRIDX, DCMD_BUF0, DCMD_CSIZE, DCMD_DEST,
        DCMD_RES, ENABLED, ERR_ADDR, ERR_CMD, ERR_CNT, ERR_COND, ERROR, FIFO_RESET, GCTRL, HALTED,
        HWFEATURES2, HWID, INTRP_MASK_CMP, INTRP_MASK_DCMP, INTRP_MASK_ERROR, INTRP_STS_ERROR,
        RESULT, SIZE_LIMIT, STRIDE,
    },
};
use hw::{BusAddr, Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Sim, SimDma, Width};

/// Hardware controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// HWFEATURES2, including result support and number of commands.
    pub features: u64,
    /// Global and FIFO reset latency.
    pub reset: Duration,
    /// Per-descriptor delay.
    pub compress: Duration,
    /// Per-slot latency, slots proceed concurrently.
    pub decompress: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            features: (1 << 23) | (1 << 22) | (4 << 16) | (8 << 8) | 1,
            reset: us(3),
            compress: us(10),
            decompress: us(5),
        }
    }
}
/// Hardware events and fault controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// Freeze or release the global reset bit.
    Global(bool),
    /// Freeze or release the FIFO reset bit.
    Fifo(bool),
    /// Pause or resume compression.
    Compression(bool),
    /// Pause or resume decompression.
    Decompression(bool),
    /// Replace the next descriptor's three-bit result code.
    Descriptor(u8),
    /// Supply an invalid six-bit block selection on the next result.
    Selection(u8),
    /// Override the completed FIFO cursor.
    Completed(u16),
    /// Replace the next DCMD terminal status.
    Command(u8),
    /// Latch a device error condition.
    Error(u64),
    /// External domain reset.
    Reset,
}
/// One bank of native-width 64-bit registers.
pub struct Model<C = Runs> {
    cfg: ModelConfig,
    codec: C,
    presence: Presence,
    regs: [u64; 512],
    global: Option<Instant>,
    fifo: Option<Instant>,
    work: Option<Instant>,
    commands: [Option<Instant>; 8],
    stalled: [bool; 4],
    desc: Option<u8>,
    selection: Option<u8>,
    command: Option<u8>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Attach the test codec.
    pub fn new(cfg: ModelConfig) -> Self {
        Self::with_codec(cfg, Runs)
    }
}
impl<C: Codec> Model<C> {
    /// Use an independently supplied byte codec.
    pub fn with_codec(cfg: ModelConfig, codec: C) -> Self {
        let mut m = Self {
            cfg,
            codec,
            presence: Presence::new(0x1000),
            regs: [0; 512],
            global: None,
            fifo: None,
            work: None,
            commands: [None; 8],
            stalled: [false; 4],
            desc: None,
            selection: None,
            command: None,
        };
        m.reset();
        m
    }
    /// Initial timing and feature controls.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the register window and cease DMA.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Read a register without time or trace effects.
    pub fn peek(&self, r: Reg<u64>) -> u64 {
        self.regs[r.offset / 8]
    }
    fn set(&mut self, r: Reg<u64>, word: u64) {
        self.regs[r.offset / 8] = word;
    }
    fn reset(&mut self) {
        self.regs.fill(0);
        self.set(HWID, 0x0001_0001);
        self.set(HWFEATURES2, self.cfg.features);
        self.set(INTRP_MASK_ERROR, u64::MAX);
        self.set(INTRP_MASK_CMP, u64::MAX);
        self.set(INTRP_MASK_DCMP, u64::MAX);
        self.global = None;
        self.fifo = None;
        self.work = None;
        self.commands.fill(None);
    }
    /// Change run-time behavior.
    pub fn inject(&mut self, e: Injection) {
        match e {
            Injection::Global(v) => self.stalled[0] = v,
            Injection::Fifo(v) => self.stalled[1] = v,
            Injection::Compression(v) => self.stalled[2] = v,
            Injection::Decompression(v) => self.stalled[3] = v,
            Injection::Descriptor(n) => self.desc = Some(n & 7),
            Injection::Selection(n) => self.selection = Some(n & 0x3f),
            Injection::Completed(i) => {
                self.set(CDESC_CTRL, self.peek(CDESC_CTRL) & !0xffff | u64::from(i));
            }
            Injection::Command(n) => self.command = Some(n & 7),
            Injection::Error(cond) => self.error(cond),
            Injection::Reset => self.reset(),
        }
    }
    fn error(&mut self, cond: u64) {
        self.set(ERR_COND, cond);
        self.set(INTRP_STS_ERROR, self.peek(INTRP_STS_ERROR) | 1);
        self.set(ERR_CNT, self.peek(ERR_CNT).saturating_add(1));
    }
    fn start_fifo(&mut self, now: Instant) {
        let ctrl = self.peek(CDESC_CTRL);
        if self.work.is_none()
            && ctrl & (ENABLED | HALTED) == ENABLED
            && (ctrl & 0xffff) != self.peek(CDESC_WRIDX)
        {
            self.work = Some(now + self.cfg.compress);
            self.set(CDESC_CTRL, ctrl | BUSY);
        }
    }
    fn next(&self) -> Option<Instant> {
        let dcmd = self.commands.iter().copied().flatten().min();
        [self.global, self.fifo, self.work, dcmd]
            .into_iter()
            .zip(self.stalled)
            .filter_map(|(deadline, stalled)| if stalled { None } else { deadline })
            .min()
    }
    fn store(&mut self, cx: &mut Ctx, o: usize, v: u64) {
        if (DCMD_RES.offset..0xa00).contains(&o) && (o - DCMD_RES.offset).is_multiple_of(STRIDE) {
            assert_ne!(
                self.cfg.features & (1 << 23),
                0,
                "write to absent result bank"
            );
        }
        match o {
            x if x == GCTRL.offset => {
                self.set(GCTRL, 1);
                self.global = Some(cx.now() + self.cfg.reset);
            }
            x if x == CDESC_CTRL.offset => {
                if v & FIFO_RESET != 0 {
                    self.set(CDESC_CTRL, FIFO_RESET);
                    self.fifo = Some(cx.now() + self.cfg.reset);
                    self.work = None;
                } else {
                    self.set(
                        CDESC_CTRL,
                        self.peek(CDESC_CTRL) & (0xffff | BUSY | HALTED | ERROR)
                            | v & (ENABLED | SIZE_LIMIT),
                    );
                    self.start_fifo(cx.now());
                }
            }
            x if x == CDESC_WRIDX.offset => {
                self.set(CDESC_WRIDX, v & 0xffff);
                self.start_fifo(cx.now());
            }
            x if x == INTRP_STS_ERROR.offset => {
                self.set(INTRP_STS_ERROR, self.peek(INTRP_STS_ERROR) & !v);
            }
            x if (DCMD_DEST.offset..0xa00).contains(&x)
                && (x - DCMD_DEST.offset).is_multiple_of(STRIDE) =>
            {
                let i = (x - DCMD_DEST.offset) / STRIDE;
                assert!(self.commands[i].is_none());
                self.regs[x / 8] = v;
                if v & 0xe == 0xe {
                    self.commands[i] = Some(cx.now() + self.cfg.decompress);
                }
            }
            _ => self.regs[o / 8] = v,
        }
    }

    fn compress(&mut self, cx: &mut Ctx) {
        let loc = self.peek(CDESC_LOC);
        let depth = 1u64 << (loc & 15);
        let idx = self.peek(CDESC_CTRL) & 0xffff;
        let desc = BusAddr((loc & !63) + (idx & (depth - 1)) * 64);
        let control = cx.bus().read_u64_le(desc.offset(8));
        let a = cx.bus().read_u64_le(desc.offset(16));
        let b = cx.bus().read_u64_le(desc.offset(24));
        let dst = BusAddr(a & (a - 1));
        let split = (control >> 8) & 3 == 2;
        assert_eq!(control & 0xe, 0xe);
        if split {
            assert_eq!(a & 0xfff, 1024);
            assert_eq!(b, dst.0 + 2048 + 512);
        } else {
            assert_eq!(a & 0xfff, 2048);
            assert_eq!(b, 0);
        }
        let mut page = [0; PAGE];
        cx.bus().read(BusAddr(control & !4095), &mut page);
        let encoded = self.codec.compress(&page);
        let (code, selection, offset, bytes): (u8, u8, u64, &[u8]) = if page.iter().all(|x| *x == 0)
        {
            (4, 0, 0, &[])
        } else if encoded.len() > 3072 {
            if split {
                (3, 0, 0, &[])
            } else {
                (2, 1, 0, &page)
            }
        } else if !split {
            (1, 1, 0, &encoded)
        } else {
            match encoded.len() {
                0..=1024 => (1, 2, 2048, &encoded),
                1025..=2048 => (1, 1, 0, &encoded),
                _ => (1, 3, 0, &encoded),
            }
        };
        let outcome = self.desc.take().unwrap_or(code);
        if matches!(outcome, 1 | 2) && !bytes.is_empty() {
            cx.bus().write(dst.offset(offset), bytes);
        }
        let result = u64::from(self.selection.take().unwrap_or(selection))
            | (bytes.len() as u64) << 16
            | u64::from(self.codec.hash(&page)) << 32;
        cx.bus().write_u64_le(desc, result);
        cx.bus()
            .write_u64_le(desc.offset(8), control & !0xe | u64::from(outcome) << 1);
        let next = (idx + 1) & (depth * 2 - 1);
        let mut ctrl = self.peek(CDESC_CTRL) & !(BUSY | 0xffff) | next;
        if outcome == 6 {
            ctrl |= ERROR | HALTED;
            self.set(ERR_ADDR, desc.0 | 2);
            self.set(ERR_CMD, idx << 16 | 0x92);
            self.error(0x50);
        } else if outcome == 5 {
            self.error(0x10);
        }
        self.set(CDESC_RDIDX, next);
        self.set(CDESC_CTRL, ctrl);
    }
    fn decompress(&mut self, cx: &mut Ctx, i: usize) {
        let control = self.peek(DCMD_CSIZE.at(i, STRIDE));
        let dest = self.peek(DCMD_DEST.at(i, STRIDE));
        let result = self.peek(DCMD_RES.at(i, STRIDE));
        let input = self.peek(DCMD_BUF0.at(i, STRIDE));
        let n = ((control >> 16) & 0xffff) as usize;
        let size = 32 << (input >> 60);
        let src = BusAddr(input & 0x00ff_ffff_ffff);
        assert!(n <= size && (64..=PAGE).contains(&size) && src.is_aligned(size as u64));
        let mut stream = vec![0; n];
        cx.bus().read(src, &mut stream);
        let code = match self.codec.decompress(&stream) {
            None => 4,
            Some(p) if control & 1 != 0 && self.codec.hash(&p) != (control >> 32) as u32 => 6,
            Some(p) => {
                cx.bus().write(BusAddr(dest & !4095), &p);
                1
            }
        };
        let status = self.command.take().unwrap_or(code);
        let word = dest & !0xe | u64::from(status) << 1;
        self.set(DCMD_DEST.at(i, STRIDE), word);
        if result & RESULT != 0 {
            cx.bus()
                .write_u64_le(BusAddr(result & 0x00ff_ffff_fff8), word);
        }
        if matches!(status, 4 | 6) {
            self.error(0x20);
        }
    }
}

impl<C: Codec> Device for Model<C> {
    fn mmio_read(&mut self, _: &mut Ctx, o: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(o, w) {
            return v;
        }
        assert!(matches!(w, Width::W64) && o.is_multiple_of(8));
        self.regs[o / 8]
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            assert!(matches!(w, Width::W64) && o.is_multiple_of(8));
            self.store(cx, o, v);
            if let Some(t) = self.next() {
                cx.wake_at(t);
            }
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let now = cx.now();
        if !self.stalled[0] && self.global.is_some_and(|t| t <= now) {
            self.reset();
        }
        if !self.stalled[1] && self.fifo.is_some_and(|t| t <= now) {
            self.set(CDESC_CTRL, 0);
            self.set(CDESC_RDIDX, 0);
            self.set(CDESC_WRIDX, 0);
            self.fifo = None;
        }
        if !self.stalled[2]
            && let Some(t) = self.work
            && t <= now
        {
            self.work = None;
            self.compress(cx);
            self.start_fifo(now);
        }
        if !self.stalled[3] {
            for i in 0..self.commands.len() {
                if self.commands[i].is_some_and(|at| at <= now) {
                    self.commands[i] = None;
                    self.decompress(cx, i);
                }
            }
        }
        self.next()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.peek(INTRP_STS_ERROR) & !self.peek(INTRP_MASK_ERROR) != 0
    }
}
/// Allocate disjoint buffers on the simulator bus for one engine.
pub fn buffers<C: Codec>(
    s: &Sim<Model<C>>,
    cfg: Config,
    result: bool,
) -> Buffers<SimDma<Model<C>>> {
    let banks = usize::from(cfg.commands);
    Buffers {
        fifo: s.alloc(cfg.depth as usize * DESCRIPTOR, DESCRIPTOR as u64),
        outputs: s.alloc(cfg.depth as usize * PAGE, PAGE as u64),
        bounce: s.alloc(banks * PAGE, PAGE as u64),
        results: result.then(|| s.alloc(banks * RESULT_BYTES, RESULT_BYTES as u64)),
    }
}
