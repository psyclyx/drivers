//! Link model for CSIS 5.4 and 8.0. The receiver decodes active
//! shadow registers, tracks overlapping frames, schedules synthetic
//! sensor input, and latches lane, channel and size errors.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use csi2::{DataType, Lanes, PacketId, Phy, frame, wire};
use exynos_csis::{Irq, Receiver, Summary, regs as r};
use hw::{Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Image accepted by one output, retaining the incoming packet bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Accepted<'a> {
    /// Physical output chosen by the active shadow filters.
    pub output: u8,
    /// Borrowed frame including payload integrity diagnostics.
    pub image: frame::Frame<'a>,
}

/// Window size.
pub const SIZE: usize = 0x800;

/// Simulated revision and timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Full version word.
    pub version: u32,
    /// Reset propagation.
    pub reset: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::V80,
            reset: us(30),
        }
    }
}

/// One-shot event or persistent fault.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Ignore reset completion.
    Reset,
    /// Preserve masked bits at one register.
    Stuck(Reg<u32>, u32),
    /// Latch a status snapshot.
    Status(Irq),
    /// Supply a test PHY_STATUS word until the next frame.
    Phy(u32),
    /// Resume normal register and reset behavior.
    Recover,
}

/// A complete sensor frame, measured at the receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Input VC and data type.
    pub id: PacketId,
    /// Observed width.
    pub width: u16,
    /// Observed height.
    pub height: u16,
}

/// Behavioral receiver model. No pixel processing or analog simulation.
pub struct CsisModel {
    cfg: ModelConfig,
    presence: Presence,
    words: Vec<u32>,
    reset: Option<Instant>,
    stuck_reset: bool,
    stuck: Option<(Reg<u32>, u32)>,
    resets: u32,
    pending: u32,
    scheduled: Vec<(Instant, Frame)>,
}

impl CsisModel {
    /// Empty, disabled receiver.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut device = Self {
            cfg,
            presence: Presence::new(SIZE),
            words: vec![0; SIZE / 4],
            reset: None,
            stuck_reset: false,
            stuck: None,
            resets: 0,
            pending: 0,
            scheduled: Vec::new(),
        };
        device.defaults();
        device
    }
    /// Revision and timing.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Disconnect the window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Register inspection.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.words[reg.offset / 4]
    }
    /// Number of completed soft resets.
    #[must_use]
    pub const fn resets(&self) -> u32 {
        self.resets
    }
    /// Channels between start and end.
    #[must_use]
    pub const fn pending(&self) -> u32 {
        self.pending
    }
    /// Receiver and PHY data gates are open.
    #[must_use]
    pub fn enabled(&self) -> bool {
        self.presence.is_present()
            && self.word(r::COMMON) & 3 == 1
            && self.word(r::PHY) & 1 != 0
            && self.word(r::PHY) & 0x1e != 0
    }
    fn outputs(&self) -> usize {
        if self.cfg.version >> 16 == 0x0504 {
            6
        } else {
            10
        }
    }
    fn set(&mut self, reg: Reg<u32>, v: u32) {
        self.words[reg.offset / 4] = v;
    }
    fn latch(&mut self, reg: Reg<u32>, v: u32) {
        self.words[reg.offset / 4] |= v;
    }
    fn defaults(&mut self) {
        self.words.fill(0);
        self.pending = 0;
        self.set(r::VERSION, self.cfg.version);
        let count = self.outputs();
        self.set(r::COMMON, if count == 6 { 0x4000 } else { 0x2000 });
        self.set(r::PHY_STATUS, 0xf1);
        self.set(r::LRTE, 0x7fff_7fff);
        for i in 0..count {
            self.set(r::FORMAT.at(i, 16), 0xfc);
            self.set(r::SIZE.at(i, 16), 0x8000_8000);
        }
        self.shadow(u32::MAX);
        for reg in [
            r::START_MASK,
            r::END_MASK,
            r::LINE_END_MASK,
            r::BAD_WIDTH_MASK,
            r::BAD_HEIGHT_MASK,
            r::LOST_START_MASK,
            r::LOST_END_MASK,
        ] {
            self.set(reg, if count == 6 { 0x3f } else { u32::MAX });
        }
    }
    fn shadow(&mut self, channels: u32) {
        for i in 0..self.outputs() {
            if channels & (1 << i) == 0 {
                continue;
            }
            self.set(r::ACTIVE_FORMAT.at(i, 16), self.word(r::FORMAT.at(i, 16)));
            self.set(r::ACTIVE_SIZE.at(i, 16), self.word(r::SIZE.at(i, 16)));
            self.set(r::ACTIVE_SYNC.at(i, 16), self.word(r::SYNC.at(i, 16)));
        }
    }
    /// Inject raw status independently of programmed filters or masks,
    /// or change persistent fault state.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Reset => self.stuck_reset = true,
            Fault::Stuck(reg, bits) => self.stuck = Some((reg, bits)),
            Fault::Phy(v) => self.set(r::PHY_STATUS, v),
            Fault::Status(i) => {
                for (reg, val) in [
                    (r::SOURCE0, i.receiver.0),
                    (r::SOURCE1, i.summary.0),
                    (r::START, i.start),
                    (r::END, i.end),
                    (r::LINE_END, i.line),
                    (r::BAD_WIDTH, i.width),
                    (r::BAD_HEIGHT, i.height),
                    (r::LOST_START, i.lost_start),
                    (r::LOST_END, i.lost_end),
                    (r::DEBUG, i.debug),
                ] {
                    self.latch(reg, val);
                }
            }
            Fault::Recover => {
                self.stuck = None;
                self.stuck_reset = false;
            }
        }
    }

    fn filter(&self, id: PacketId) -> Option<usize> {
        let mode = (self.word(r::COMMON) >> 10) & 3;
        (0..self.outputs()).find(|&i| {
            let f = self.word(r::ACTIVE_FORMAT.at(i, 16));
            let dt = ((f >> 2) & 63) as u8;
            let vc = ((f >> 16) & 31) as u8;
            if dt == 63 {
                return false;
            }
            match mode {
                0 => i == 0,
                1 => dt == id.dt().bits(),
                2 => vc == id.vc(),
                _ => dt == id.dt().bits() && vc == id.vc(),
            }
        })
    }
    fn event(&mut self, bank: Reg<u32>, mask: Reg<u32>, summary: Summary, bit: u32) {
        self.latch(bank, bit);
        if self.word(mask) & bit != 0 {
            self.latch(r::SOURCE1, summary.0);
        }
    }
    /// Check the programmed lane count, PHY type and receiver mapping.
    #[must_use]
    pub fn connected(&self, lanes: Lanes) -> bool {
        let common = self.word(r::COMMON);
        self.enabled()
            && lanes.is_identity()
            && ((common >> 8) & 3) + 1 == u32::from(lanes.count())
            && (common & r::TRIOS != 0) == (lanes.phy() == Phy::Cphy)
    }

    /// Pass a lane-merged raw or embedded-byte trace through the
    /// selected stream's filters and resolution checks. Each checksum
    /// error latches a receiver fault and preserves the affected rows.
    /// Invalid headers prevent the frame from being delivered.
    pub fn receive<'a>(
        &mut self,
        lanes: Lanes,
        id: PacketId,
        bytes: &'a [u8],
    ) -> Result<Option<Accepted<'a>>, frame::Error> {
        if !self.connected(lanes) {
            return Ok(None);
        }
        let (image, _) = frame::Frame::inspect(lanes, id, bytes).inspect_err(|e| {
            let source = match e {
                frame::Error::Wire(wire::Error::Ecc(_)) => Receiver::ECC,
                frame::Error::Wire(wire::Error::HeaderCrc | wire::Error::Conflict) => {
                    Receiver::CRC_PH
                }
                frame::Error::Wire(wire::Error::Filler | wire::Error::Length) => Receiver::MAL_CRC,
                _ => Receiver::ID,
            };
            self.latch(r::SOURCE0, source.0);
        })?;
        let report = image.report();
        if report.stats.damaged != 0 {
            self.latch(r::SOURCE0, Receiver::CRC.0);
        }
        let width = if id.dt() == DataType::EMBEDDED8 || (0x30..=0x37).contains(&id.dt().bits()) {
            report.word_count
        } else if let Some(w) = report.width().and_then(|w| u16::try_from(w).ok()) {
            w
        } else {
            self.latch(r::SOURCE0, Receiver::ID.0);
            return Err(frame::Error::WordCount);
        };
        Ok(self
            .frame(Frame {
                id,
                width,
                height: report.rows,
            })
            .map(|output| Accepted { output, image }))
    }

    /// Start a frame. Return the selected local output.
    pub fn begin(&mut self, id: PacketId) -> Option<u8> {
        if !self.enabled() {
            return None;
        }
        let i = self.filter(id)?;
        let bit = 1 << i;
        if self.pending & bit != 0 {
            self.event(r::LOST_END, r::LOST_END_MASK, Summary::LOST_END, bit);
        }
        self.pending |= bit;
        self.set(r::PHY_STATUS, 0);
        let count = r::COUNT.at(i, 4);
        self.set(count, self.word(count).wrapping_add(1));
        self.event(r::START, r::START_MASK, Summary::START, bit);
        Some(i as u8)
    }
    /// Reach a particular line on an active output.
    pub fn line(&mut self, output: u8, n: u16) {
        let i = usize::from(output);
        if i >= self.outputs() || self.pending & (1 << i) == 0 {
            return;
        }
        if n != 0 && self.word(r::LINE.at(i, 4)) == u32::from(n) {
            self.event(r::LINE_END, r::LINE_END_MASK, Summary::LINE, 1 << i);
        }
    }
    /// Finish a frame, checking for missing starts and resolution mismatch.
    pub fn end(&mut self, output: u8, width: u16, height: u16) {
        let i = usize::from(output);
        if !self.enabled() || i >= self.outputs() {
            return;
        }
        let bit = 1 << i;
        if self.pending & bit == 0 {
            self.event(r::LOST_START, r::LOST_START_MASK, Summary::LOST_START, bit);
        }
        let size = self.word(r::ACTIVE_SIZE.at(i, 16));
        if size & 0xffff != u32::from(width) {
            self.event(r::BAD_WIDTH, r::BAD_WIDTH_MASK, Summary::WIDTH, bit);
        }
        if size >> 16 != u32::from(height) {
            self.event(r::BAD_HEIGHT, r::BAD_HEIGHT_MASK, Summary::HEIGHT, bit);
        }
        self.event(r::END, r::END_MASK, Summary::END, bit);
        self.pending &= !bit;
        if self.pending == 0 {
            self.set(r::PHY_STATUS, 0xf1);
        }
    }
    /// Pass a complete frame through the current filter.
    pub fn frame(&mut self, input: Frame) -> Option<u8> {
        let out = self.begin(input.id)?;
        let selected = self.word(r::LINE.at(usize::from(out), 4));
        if selected <= u32::from(input.height) {
            self.line(out, selected as u16);
        }
        self.end(out, input.width, input.height);
        Some(out)
    }
    /// Queue one complete frame for delivery after a virtual delay.
    pub fn schedule(&mut self, cx: &mut Ctx, delay: Duration, input: Frame) {
        let at = cx.now() + delay;
        self.scheduled.push((at, input));
        self.scheduled.sort_by_key(|e| core::cmp::Reverse(e.0));
        cx.wake_at(at);
    }
}

impl DwordRegs for CsisModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.words[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, value: u32) {
        let old = self.words[off / 4];
        let mask = self
            .stuck
            .filter(|(r, _)| r.offset == off)
            .map_or(0, |(_, m)| m);
        let v = (old & mask) | (value & !mask);
        if off == r::VERSION.offset || off == r::PHY_STATUS.offset || (0x240..0x2e0).contains(&off)
        {
            return;
        }
        if [
            r::SOURCE0,
            r::SOURCE1,
            r::START,
            r::END,
            r::LINE_END,
            r::BAD_WIDTH,
            r::BAD_HEIGHT,
            r::LOST_START,
            r::LOST_END,
            r::DEBUG,
        ]
        .iter()
        .any(|r| r.offset == off)
        {
            self.words[off / 4] &= !(value & !mask);
            return;
        }
        self.words[off / 4] = v;
        if off == r::SHADOW.offset {
            self.shadow(v);
        }
        if off == r::COMMON.offset {
            if v & 2 != 0 {
                let at = cx.now() + self.cfg.reset;
                self.reset = Some(at);
                cx.wake_at(at);
            }
            if v & 1 == 0 {
                self.pending = 0;
                self.set(r::PHY_STATUS, 0xf1);
            }
            if v & 1 != 0 && self.word(r::PHY) & 1 == 0 {
                self.latch(r::SOURCE0, Receiver::CONFIG.0);
            }
        }
    }
}
impl Device for CsisModel {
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
        if !self.stuck_reset && self.reset.is_some_and(|at| at <= cx.now()) {
            self.reset = None;
            self.resets = self.resets.saturating_add(1);
            self.defaults();
        }
        while self.scheduled.last().is_some_and(|e| e.0 <= cx.now()) {
            if let Some((_, input)) = self.scheduled.pop() {
                self.frame(input);
            }
        }
        self.reset
            .filter(|_| !self.stuck_reset)
            .into_iter()
            .chain(self.scheduled.last().map(|e| e.0))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && [
                (r::SOURCE0, r::MASK0),
                (r::SOURCE1, r::MASK1),
                (r::START, r::START_MASK),
                (r::END, r::END_MASK),
                (r::DEBUG, r::DEBUG_MASK),
            ]
            .iter()
            .any(|&(src, mask)| self.word(src) & self.word(mask) != 0)
    }
}
