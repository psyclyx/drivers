//! TFE 530 model with four inputs, ten double-buffered write masters,
//! camera-frame delivery, nested IRQ latches and bus faults.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
mod capture;
pub mod dual;
pub use capture::{Outcome, Payload};
use core::time::Duration;
use hw::{DmaBuffer, Instant, Reg, time::us};
use qcom_tfe::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;

/// Aperture including the leading decoder window.
pub const SIZE: usize = 0x5000;
/// Independent timing and revision parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Frontend revision.
    pub version: u32,
    /// Reset latency.
    pub reset: Duration,
    /// Initial CORE_CFG_1 value.
    pub core_cfg1: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x5003_0000,
            reset: us(150),
            core_cfg1: 1,
        }
    }
}
/// Device fault injection.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Hold the global reset busy.
    Stuck,
    /// Discard writes at one register until recovery.
    Drop(Reg<u32>),
    /// Discard nonzero module configuration.
    Discard,
    /// Inject an input error into status words zero and two.
    Input(u32, u32),
    /// Inject a write bus error and violation information.
    Bus {
        /// IRQ bits.
        status: u32,
        /// CCIF violations.
        ccif: u32,
        /// Overflowing clients.
        overflow: u32,
        /// Size mismatch.
        size: u32,
    },
    /// Substitute a single last-consumed address.
    Address(u32),
    /// Remove persistent faults.
    Recover,
}
#[derive(Debug, Clone, Copy)]
struct Buffer {
    addr: u32,
    bytes: u32,
    width: u16,
    height: u16,
    start: u32,
    stride: u32,
    pack: u32,
    frame: bool,
}
/// Register-backed frontend.
pub struct TfeModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    queues: [VecDeque<Buffer>; 10],
    staged: [bool; 10],
    phase: [u8; 10],
    mapped: Vec<(u64, usize, bool)>,
    secure: bool,
    reset: Option<Instant>,
    resets: usize,
    stuck: bool,
    discard: bool,
    dropped: Option<Reg<u32>>,
    substitute: Option<u32>,
}
impl TfeModel {
    /// Start without routes or DMA mappings.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[r::HW_VERSION.offset / 4] = cfg.version;
        regs[r::CORE_CFG_1.offset / 4] = cfg.core_cfg1;
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs,
            queues: core::array::from_fn(|_| VecDeque::new()),
            staged: [false; 10],
            phase: [0; 10],
            mapped: Vec::new(),
            secure: false,
            reset: None,
            resets: 0,
            stuck: false,
            discard: false,
            dropped: None,
            substitute: None,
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
    /// Make a buffer allocated by this model's [`sim::Sim`] visible.
    pub fn map<D: DmaBuffer>(&mut self, d: &D) {
        self.mapped.push((d.bus_addr().0, d.len(), false));
    }
    /// Simulate a separately authorized physical memory assignment.
    /// Enable protected camera routing before activating the writer.
    pub fn map_protected(&mut self, range: hw::Segment) {
        self.mapped.push((range.addr.0, range.len as usize, true));
    }
    /// Select the external camera domain for eligible output masters.
    /// This state is independent of the ordinary TFE command registers.
    pub fn protect_images(&mut self, enabled: bool) {
        self.secure = enabled;
    }
    /// Revoke all DMA mappings.
    pub fn unmap_all(&mut self) {
        self.mapped.clear();
    }
    /// Inspect a stored register.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    /// Completed reset count.
    #[must_use]
    pub const fn resets(&self) -> usize {
        self.resets
    }
    /// Buffered hardware addresses for a write master.
    #[must_use]
    pub fn queued(&self, wm: usize) -> usize {
        self.queues.get(wm).map_or(0, VecDeque::len)
    }
    /// Active or synthetic fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Drop(reg) => self.dropped = Some(reg),
            Fault::Stuck => self.stuck = true,
            Fault::Discard => self.discard = true,
            Fault::Input(a, c) => {
                self.raise(r::TOP_IRQ_STATUS, a);
                self.raise(r::TOP_IRQ_STATUS.at(2, 4), c);
            }
            Fault::Bus {
                status,
                ccif,
                overflow,
                size,
            } => {
                self.raise(r::CCIF_VIOLATION_STATUS, ccif);
                self.raise(r::OVERFLOW_STATUS, overflow);
                self.raise(r::IMAGE_SIZE_VIOLATION_STATUS, size);
                self.raise_bus(status);
            }
            Fault::Address(a) => self.substitute = Some(a),
            Fault::Recover => {
                self.stuck = false;
                self.discard = false;
                self.dropped = None;
                self.substitute = None;
            }
        }
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn raise(&mut self, r: Reg<u32>, bits: u32) {
        self.regs[r.offset / 4] |= bits;
    }
    fn raise_bus(&mut self, bits: u32) {
        self.raise(r::BUS_IRQ_STATUS, bits);
        if self.word(r::BUS_IRQ_MASK) & bits != 0 {
            self.raise(r::TOP_IRQ_STATUS, 2);
        }
    }
    fn clear(&mut self, status: Reg<u32>, staged: Reg<u32>, n: usize) {
        for i in 0..n {
            let mask = core::mem::take(&mut self.regs[staged.at(i, 4).offset / 4]);
            self.regs[status.at(i, 4).offset / 4] &= !mask;
        }
    }
    fn finish_reset(&mut self) {
        self.reset = None;
        self.resets += 1;
        for q in &mut self.queues {
            q.clear();
        }
        self.staged = [false; 10];
        self.phase = [0; 10];
        let mask = self.word(r::TOP_IRQ_MASK);
        self.regs[0x1000 / 4..].fill(0);
        self.set(r::HW_VERSION, self.cfg.version);
        self.set(r::CORE_CFG_1, self.cfg.core_cfg1);
        self.set(r::TOP_IRQ_MASK, mask);
        self.raise(r::TOP_IRQ_STATUS, 1);
    }
    fn update(&mut self, groups: u32) {
        for i in 0usize..10 {
            let group = i.saturating_sub(6);
            if groups & (1 << group) == 0 || !self.staged[i] {
                continue;
            }
            let wm = |reg: Reg<u32>| self.word(reg.at(i, 0x100));
            let mode = wm(r::WM_CFG);
            if mode & 1 == 0 {
                continue;
            }
            let size = wm(r::WM_IMAGE_CFG_0);
            let buf = Buffer {
                addr: wm(r::WM_IMAGE_ADDR),
                bytes: wm(r::WM_FRAME_INCR),
                width: size as u16,
                height: (size >> 16) as u16,
                start: wm(r::WM_IMAGE_CFG_1),
                stride: wm(r::WM_IMAGE_CFG_2),
                pack: wm(r::WM_PACKER_CFG),
                frame: mode & 0x0001_0000 != 0,
            };
            self.staged[i] = false;
            if self.queues[i].len() == 2 {
                self.raise(r::OVERFLOW_STATUS, 1 << i);
                self.raise_bus(1 << 30);
            } else {
                self.queues[i].push_back(buf);
            }
        }
        self.raise_bus(groups & 15);
    }
}
impl DwordRegs for TfeModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off < 0x1000
            || off == r::HW_VERSION.offset
            || self.dropped.is_some_and(|reg| reg.offset == off)
        {
            return;
        }
        if self.discard && v != 0 && (0..4).any(|i| r::INPUT_MODULE_CFG.at(i, 0x200).offset == off)
        {
            return;
        }
        if off == r::TOP_IRQ_CMD.offset && v & 1 != 0 {
            self.clear(r::TOP_IRQ_STATUS, r::TOP_IRQ_CLEAR, 3);
            return;
        }
        if off == r::BUS_IRQ_CMD.offset && v & 1 != 0 {
            self.clear(r::BUS_IRQ_STATUS, r::BUS_IRQ_CLEAR, 2);
            return;
        }
        if off == r::OVERFLOW_STATUS_CLEAR.offset {
            self.regs[r::OVERFLOW_STATUS.offset / 4] &= !v;
            return;
        }
        if off == r::GLOBAL_RESET_CMD.offset && v & 1 != 0 {
            self.reset = None;
            if !self.stuck {
                let at = cx.now() + self.cfg.reset;
                self.reset = Some(at);
                cx.wake_at(at);
            }
            return;
        }
        if off == r::REG_UPDATE_CMD.offset {
            self.update(v);
            return;
        }
        for (i, staged) in self.staged.iter_mut().enumerate() {
            if off == r::WM_IMAGE_ADDR.at(i, 0x100).offset {
                *staged = true;
            }
        }
        self.regs[off / 4] = v;
    }
}
impl Device for TfeModel {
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
        let at = self.reset?;
        if at > cx.now() {
            return Some(at);
        }
        self.finish_reset();
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (0..3).any(|i| {
                self.word(r::TOP_IRQ_STATUS.at(i, 4)) & self.word(r::TOP_IRQ_MASK.at(i, 4)) != 0
            })
    }
}
