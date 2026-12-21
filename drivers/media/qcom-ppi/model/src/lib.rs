//! PPI 1.0 model. Staged reset and IRQ commands, forwarding mode
//! and three independent producer/consumer FIFO levels.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use csi2::Phy;
use hw::{Instant, Reg, time::us};
use qcom_ppi::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated hardware window.
pub const SIZE: usize = 0x200;

/// Independent device parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Revision register.
    pub version: u32,
    /// Time before the reset-done latch is set.
    pub reset: Duration,
    /// Simulated number of buffered words per slice.
    pub depth: u16,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::V100,
            reset: us(50),
            depth: 16,
        }
    }
}

/// Persistent faults or one-shot status injection.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Prevent reset completion.
    Stuck,
    /// Ignore module configuration.
    Discard,
    /// Set raw IRQ latches.
    Status(u32),
    /// Remove persistent faults.
    Recover,
}

/// Bridge model.
pub struct PpiModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    fifo: [u16; 3],
    pending: Option<Instant>,
    resets: usize,
    stuck: bool,
    discard: bool,
}

impl PpiModel {
    /// Ready for a reset.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[r::HW_VERSION.offset / 4] = cfg.version;
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs,
            fifo: [0; 3],
            pending: None,
            resets: 0,
            stuck: false,
            discard: false,
        }
    }
    /// Hardware parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Disconnect the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Change fault state.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stuck => self.stuck = true,
            Fault::Discard => self.discard = true,
            Fault::Status(v) => self.regs[r::IRQ_STATUS.offset / 4] |= v,
            Fault::Recover => {
                self.stuck = false;
                self.discard = false;
            }
        }
    }
    /// Completed resets.
    #[must_use]
    pub const fn resets(&self) -> usize {
        self.resets
    }
    /// Register inspection.
    #[must_use]
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// Current mode, or no forwarding.
    #[must_use]
    pub fn phy(&self) -> Option<Phy> {
        if !self.presence.is_present() {
            return None;
        }
        match self.word(r::MODULE_CFG) & 0x73 {
            0x70 => Some(Phy::Dphy),
            0x73 => Some(Phy::Cphy),
            _ => None,
        }
    }
    /// Accept up to `words` words on a slice and signal excess.
    #[must_use]
    pub fn push(&mut self, slice: usize, words: u16) -> u16 {
        if self.phy().is_none() || slice >= 3 {
            return 0;
        }
        let n = words.min(self.cfg.depth - self.fifo[slice]);
        self.fifo[slice] += n;
        if words > n {
            self.regs[r::IRQ_STATUS.offset / 4] |= 2 << slice;
        }
        n
    }
    /// Consume available words after the clock crossing.
    #[must_use]
    pub fn pop(&mut self, slice: usize, words: u16) -> u16 {
        if self.phy().is_none() || slice >= 3 {
            return 0;
        }
        let n = words.min(self.fifo[slice]);
        self.fifo[slice] -= n;
        n
    }
}
impl DwordRegs for PpiModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off == r::MODULE_CFG.offset && self.discard {
            return;
        }
        if off == r::IRQ_CMD.offset {
            if v & 1 != 0 {
                let clear = core::mem::take(&mut self.regs[r::IRQ_CLEAR.offset / 4]);
                self.regs[r::IRQ_STATUS.offset / 4] &= !clear;
            }
            if v & 2 != 0 && self.word(r::RST_CMD) == 1 && self.word(r::IRQ_SET) & 1 != 0 {
                self.regs[r::RST_CMD.offset / 4] = 0;
                self.regs[r::IRQ_SET.offset / 4] = 0;
                self.pending = (!self.stuck).then_some(cx.now() + self.cfg.reset);
            }
            return;
        }
        self.regs[off / 4] = v;
    }
}
impl Device for PpiModel {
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
        let at = self.pending?;
        if at > cx.now() {
            return Some(at);
        }
        self.pending = None;
        self.resets += 1;
        self.fifo = [0; 3];
        self.regs[r::MODULE_CFG.offset / 4] = 0;
        self.regs[r::IRQ_STATUS.offset / 4] = 1;
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.word(r::IRQ_MASK) & self.word(r::IRQ_STATUS) != 0
    }
}
