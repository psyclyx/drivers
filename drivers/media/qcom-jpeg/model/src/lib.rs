//! JPEG encoder and scaler DMA model: command, interrupt and reset
//! behavior around a trivial data path. The pipeline registers of the real
//! blocks are undocumented, so [`ModelConfig`] names three registers of its
//! own for source, target and length. They are test fixtures, not hardware
//! facts, and the "encoder" merely inverts its input.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use hw::{BusAddr, Instant, time::us};
use qcom_jpeg::{Block, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Register window.
pub const SIZE: usize = 0x1000;

/// Timing and fixtures.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Version word.
    pub version: u32,
    /// Reset and stop acknowledgment.
    pub settle: Duration,
    /// Time of a pass.
    pub pass: Duration,
    /// Fixture register for the low source address.
    pub source: usize,
    /// Fixture register for the low target address.
    pub target: usize,
    /// Fixture register for the byte count.
    pub length: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0708_0000,
            settle: us(100),
            pass: us(900),
            source: 0x200,
            target: 0x204,
            length: 0x208,
        }
    }
}
/// Interventions.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Ignore resets.
    DeadReset,
    /// Ignore stop commands.
    DeadStop,
    /// Never finish a pass.
    Hang,
    /// Latch these status bits now.
    Raise(u32),
    /// Clear the lasting faults.
    Recover,
}
#[derive(Clone, Copy)]
enum Event {
    Reset,
    Stop,
    Pass,
}
/// Register block with one pending event.
pub struct JpegModel {
    block: Block,
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    clean: bool,
    due: Option<(Instant, Event)>,
    dead_reset: bool,
    dead_stop: bool,
    hang: bool,
    passes: usize,
}
impl JpegModel {
    /// A powered block with unknown contents.
    #[must_use]
    pub fn new(block: Block, cfg: ModelConfig) -> Self {
        Self {
            block,
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            clean: false,
            due: None,
            dead_reset: false,
            dead_stop: false,
            hang: false,
            passes: 0,
        }
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Passes that ran to the end.
    #[must_use]
    pub const fn passes(&self) -> usize {
        self.passes
    }
    /// A register.
    #[must_use]
    pub fn word(&self, offset: usize) -> u32 {
        self.regs[offset / 4]
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::DeadReset => self.dead_reset = true,
            Fault::DeadStop => self.dead_stop = true,
            Fault::Hang => self.hang = true,
            Fault::Raise(bits) => self.raise(bits),
            Fault::Recover => {
                self.dead_reset = false;
                self.dead_stop = false;
                self.hang = false;
            }
        }
    }
    /// Reset, command, mask, clear and status offsets.
    const fn offsets(&self) -> [usize; 5] {
        match self.block {
            Block::Encoder => [
                r::ENC_RESET.offset,
                r::ENC_COMMAND.offset,
                r::ENC_IRQ_MASK.offset,
                r::ENC_IRQ_CLEAR.offset,
                r::ENC_IRQ_STATUS.offset,
            ],
            Block::Dma => [
                r::DMA_RESET.offset,
                r::DMA_COMMAND.offset,
                r::DMA_IRQ_MASK.offset,
                r::DMA_IRQ_CLEAR.offset,
                r::DMA_IRQ_STATUS.offset,
            ],
        }
    }
    fn raise(&mut self, bits: u32) {
        let status = self.offsets()[4];
        self.regs[status / 4] |= bits;
    }
    fn schedule(&mut self, cx: &mut Ctx, after: Duration, e: Event) {
        let at = cx.now() + after;
        self.due = Some((at, e));
        cx.wake_at(at);
    }
    fn pass(&mut self, cx: &mut Ctx) {
        let word = |o: usize| self.regs[o / 4];
        let len = word(self.cfg.length) as usize;
        let mut data = vec![0; len];
        let source = BusAddr(u64::from(word(self.cfg.source)));
        let target = BusAddr(u64::from(word(self.cfg.target)));
        let encoder = self.block == Block::Encoder;
        let mut good = len != 0 && cx.try_read(source, &mut data).is_ok();
        if encoder {
            for b in &mut data {
                *b = !*b;
            }
            data.truncate(len.div_ceil(2));
        }
        good = good && cx.try_write(target, &data).is_ok();
        if good {
            if encoder {
                self.regs[r::ENC_SIZE.offset / 4] = data.len() as u32;
            }
            self.passes += 1;
            self.raise(1);
        } else if encoder {
            self.raise(1 << 29);
        }
    }
}
impl DwordRegs for JpegModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == 0 {
            return self.cfg.version;
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let [reset, command, mask, clear, status] = self.offsets();
        let (reset_all, stop) = match self.block {
            Block::Encoder => (0x2003_20d3, 2),
            Block::Dma => (0x3_2083, 4),
        };
        if off == clear {
            self.regs[status / 4] &= !v;
        } else if off == reset {
            self.due = None;
            if v == reset_all && !self.dead_reset {
                let keep = [self.regs[mask / 4], self.regs[status / 4]];
                self.regs.fill(0);
                self.regs[mask / 4] = keep[0];
                self.regs[status / 4] = keep[1];
                self.schedule(cx, self.cfg.settle, Event::Reset);
            }
        } else if off == command {
            if v == stop && !self.dead_stop {
                self.schedule(cx, self.cfg.settle, Event::Stop);
            } else if v == 1 && self.clean {
                self.clean = false;
                if !self.hang {
                    self.schedule(cx, self.cfg.pass, Event::Pass);
                }
            }
        } else if off != 0 && off != status {
            self.regs[off / 4] = v;
        }
    }
}
impl Device for JpegModel {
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
        let (at, event) = self.due?;
        if !self.presence.is_present() {
            return None;
        }
        if at > cx.now() {
            return Some(at);
        }
        self.due = None;
        let (reset_done, stop_done) = match self.block {
            Block::Encoder => (1 << 28, 1 << 27),
            Block::Dma => (1 << 10, 1 << 9),
        };
        match event {
            Event::Reset => {
                self.clean = true;
                self.raise(reset_done);
            }
            Event::Stop => self.raise(stop_done),
            Event::Pass => self.pass(cx),
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        let [_, _, mask, _, status] = self.offsets();
        self.presence.is_present() && self.word(mask) & self.word(status) != 0
    }
}
