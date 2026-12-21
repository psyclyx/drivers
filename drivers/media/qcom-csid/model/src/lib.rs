//! CSID 530 register, interrupt and stream model. The receiver decodes
//! lane and filter fields from MMIO, accepts test frames, crops or
//! converts matching image rows and updates timing and byte counters.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod dual;
mod frame;
pub use frame::{Frame, Image, Output};

use core::time::Duration;
use csi2::{Lanes, Phy};
use hw::{Instant, Reg, time::us};
use qcom_csid::{Mark, Path, PathIrq, Receiver, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Decoder window.
pub const SIZE: usize = 0x1000;

/// Hardware features and completion times.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// HW_VERSION.
    pub version: u32,
    /// Whether accesses to IPP are allowed.
    pub pixel_pipe: bool,
    /// Reset propagation time.
    pub reset: Duration,
    /// Time to observe a frame-boundary halt.
    pub boundary: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::V530,
            pixel_pipe: true,
            reset: us(30),
            boundary: us(75),
        }
    }
}

/// Inject device hardware failures or latch events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Fail state-machine resets.
    LogicReset,
    /// Never complete software register reset.
    RegisterReset,
    /// Never complete a single-path reset.
    PathReset(Path),
    /// Ignore a running path's halt requests.
    Halt(Path),
    /// Discard a specific register write.
    Drop(Reg<u32>),
    /// Latch receiver status.
    Receiver(Receiver),
    /// Latch status on a single path.
    Path(Path, PathIrq),
    /// Increment the upper timestamp word on each low-word read this
    /// many times, forcing the driver to handle a torn read.
    Rollover(Path, Mark, u32),
    /// Clear all persistent hardware faults.
    Recover,
}

/// One hardware decoder.
pub struct CsidModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    faults: Vec<Fault>,
    reset: Option<(Instant, u32)>,
    path_reset: [Option<Instant>; 4],
    halting: [Option<Instant>; 4],
    rollover: Option<(Reg<u32>, u32)>,
    ping: [bool; 4],
    captured: u32,
    violations: usize,
    resets: usize,
}

impl CsidModel {
    /// No enabled paths, no pending IRQ.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            faults: Vec::new(),
            reset: None,
            path_reset: [None; 4],
            halting: [None; 4],
            rollover: None,
            ping: [true; 4],
            captured: 0,
            violations: 0,
            resets: 0,
        };
        m.set(r::HW_VERSION, cfg.version);
        for p in Path::ALL {
            m.set(p.status(), 1);
        }
        m
    }

    /// Device limits.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Disconnect the receiver aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject a fault or supply a status event.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Receiver(bits) => self.raise(r::RX_IRQ_STATUS, bits.0),
            Fault::Path(p, bits) => self.raise(p.irq(r::PATH_IRQ_STATUS), bits.0),
            Fault::Rollover(p, m, n) => self.rollover = Some((m.words(p)[0], n)),
            Fault::Recover => {
                self.faults.clear();
                self.rollover = None;
            }
            _ => self.faults.push(f),
        }
    }
    /// Number of reads or writes to an unavailable path.
    #[must_use]
    pub const fn violations(&self) -> usize {
        self.violations
    }
    /// Completed global reset strobes.
    #[must_use]
    pub const fn resets(&self) -> usize {
        self.resets
    }
    /// Inspect a register.
    #[must_use]
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn raise(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] |= v;
    }
    fn add(&mut self, r: Reg<u32>, v: u32) {
        self.set(r, self.word(r).wrapping_add(v));
    }

    /// Does the receiver select this physical input and lane order?
    #[must_use]
    pub fn connected(&self, phy: u8, lanes: Lanes) -> bool {
        let word = self.word(r::RX_CFG0);
        self.presence.is_present()
            && self.word(r::RX_CFG1) & 1 != 0
            && (word >> 20) & 7 == u32::from(phy) + 1
            && (word >> 4) & 0xffff == u32::from(lanes.assignment())
            && (word & 3) + 1 == u32::from(lanes.count())
            && ((word >> 24) & 1 != 0) == (lanes.phy() == Phy::Cphy)
    }
    /// Forwarding state, including a master's external trigger.
    #[must_use]
    pub fn running(&self, p: Path) -> bool {
        self.presence.is_present()
            && self.word(r::RX_CFG1) & 1 != 0
            && self.word(p.status()) & 1 == 0
            && self.word(p.reg(r::PATH_CFG0)) & (1 << 31) != 0
    }
    /// Apply an external pixel master's frame command.
    pub fn master(&mut self, active: bool) {
        if self.word(r::PATH_CTRL) & 0x0c == 0x0c
            && (active || !self.faults.contains(&Fault::Halt(Path::Ipp)))
        {
            self.set(r::IPP_STATUS, u32::from(!active));
        }
    }
    fn forbidden(&mut self, off: usize) -> bool {
        if !self.cfg.pixel_pipe && ((0x30..0x40).contains(&off) || (0x200..0x300).contains(&off)) {
            self.violations += 1;
            return true;
        }
        false
    }
    fn ack(&mut self, clear: Reg<u32>, status: Reg<u32>) {
        let bits = core::mem::take(&mut self.regs[clear.offset / 4]);
        self.regs[status.offset / 4] &= !bits;
    }
    fn reset_state(&mut self, strobe: u32) {
        self.resets += 1;
        if strobe & 1 != 0 {
            self.regs.fill(0);
            self.set(r::HW_VERSION, self.cfg.version);
        }
        self.path_reset = [None; 4];
        self.halting = [None; 4];
        self.ping = [true; 4];
        self.captured = 0;
        for p in Path::ALL {
            self.set(p.status(), 1);
        }
        self.raise(r::TOP_IRQ_STATUS, 1);
    }
    fn drive(&mut self, now: Instant, p: Path, v: u32) {
        let i = p as usize;
        if v & 3 == 1 {
            self.halting[i] = None;
            self.set(p.status(), 0);
        } else if !self.faults.contains(&Fault::Halt(p)) && v & 0xc != 0xc {
            if v & 3 == 2 {
                self.set(p.status(), 1);
                self.halting[i] = None;
            } else if self.word(p.status()) == 0 {
                self.halting[i] = Some(now + self.cfg.boundary);
            }
        }
    }
    fn advance(&mut self, now: Instant) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if let Some((at, v)) = self.reset
            && now >= at
        {
            self.reset = None;
            self.reset_state(v);
        }
        for p in Path::ALL {
            let i = p as usize;
            if self.path_reset[i].is_some_and(|at| now >= at) {
                self.path_reset[i] = None;
                let base = p.reg(r::PATH_CFG0).offset / 4;
                self.regs[base..base + 64].fill(0);
                self.set(p.status(), 1);
                self.ping[i] = true;
                self.raise(p.irq(r::PATH_IRQ_STATUS), 2);
            }
            if self.halting[i].is_some_and(|at| now >= at) {
                self.halting[i] = None;
                self.set(p.status(), 1);
            }
        }
        self.reset
            .map(|x| x.0)
            .into_iter()
            .chain(self.path_reset.into_iter().flatten())
            .chain(self.halting.into_iter().flatten())
            .min()
    }
}
impl DwordRegs for CsidModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if self.forbidden(off) {
            return u32::MAX;
        }
        if let Some((reg, n)) = self.rollover
            && reg.offset == off
            && n != 0
        {
            self.add(reg.at(1, 4), 1);
            self.rollover = Some((reg, n - 1));
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if self.forbidden(off) || self.faults.contains(&Fault::Drop(Reg::new(off))) {
            return;
        }
        if off == r::RST_STROBES.offset {
            let f = if v & 1 != 0 {
                Fault::RegisterReset
            } else {
                Fault::LogicReset
            };
            if !self.faults.contains(&f) {
                self.reset = Some((cx.now() + self.cfg.reset, v));
            }
            return;
        }
        if off == r::IRQ_CMD.offset && v & 1 != 0 {
            self.ack(r::TOP_IRQ_CLEAR, r::TOP_IRQ_STATUS);
            self.ack(r::RX_IRQ_CLEAR, r::RX_IRQ_STATUS);
            for p in Path::ALL {
                self.ack(p.irq(r::PATH_IRQ_CLEAR), p.irq(r::PATH_IRQ_STATUS));
            }
            return;
        }
        if off == r::RX_RST_STROBES.offset {
            self.captured &= !v;
            return;
        }
        for p in Path::ALL {
            if off == p.reg(r::PATH_RST_STROBES).offset {
                if v == p.reset_bits() && !self.faults.contains(&Fault::PathReset(p)) {
                    self.path_reset[p as usize] = Some(cx.now() + self.cfg.reset);
                }
                return;
            }
            if off == p.reg(r::PATH_CTRL).offset {
                self.drive(cx.now(), p, v);
            }
        }
        self.regs[off / 4] = v;
    }
}
impl Device for CsidModel {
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
        self.advance(cx.now())
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.word(r::TOP_IRQ_STATUS) & self.word(r::TOP_IRQ_MASK) != 0
                || self.word(r::RX_IRQ_STATUS) & self.word(r::RX_IRQ_MASK) != 0
                || Path::ALL.iter().any(|&p| {
                    self.word(p.irq(r::PATH_IRQ_STATUS)) & self.word(p.irq(r::PATH_IRQ_MASK)) != 0
                }))
    }
}
