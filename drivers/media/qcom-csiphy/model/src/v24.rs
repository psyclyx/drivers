//! CSIPHY 2.4.0 model: a reference generator with a start-up time, lanes
//! whose front end needs time after power-up, and a receiver that listens
//! only once reset is released with the code of its mode. No waveforms.

use core::time::Duration;
use csi2::{Link, Phy};
use hw::{Instant, Reg, time::us};
use qcom_csiphy::v24::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated aperture.
pub const SIZE: usize = 0x2000;

/// Hardware delays.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Reference generator start-up after reset is asserted.
    pub refgen: Duration,
    /// Front end settling after a lane powers up.
    pub analogue: Duration,
    /// Shortest accepted reset.
    pub reset: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            refgen: us(700),
            analogue: us(200),
            reset: us(20),
        }
    }
}

/// Device-side interventions.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Latch status bits in a bank from 0 through 10.
    Signal {
        /// Bank.
        bank: usize,
        /// Bits.
        bits: u8,
    },
    /// The reference generator never starts.
    DeadRefgen,
    /// Ignore writes to one register.
    Ignore(Reg<u32>),
    /// Clear the persistent faults.
    Recover,
}

/// Register and timing model.
pub struct V24Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    dead: bool,
    ignored: Option<Reg<u32>>,
    asserted: Option<Instant>,
    powered: [Option<Instant>; 8],
    violations: usize,
}

impl V24Model {
    /// Powered, reset asserted, nothing programmed.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            dead: false,
            ignored: None,
            asserted: None,
            powered: [None; 8],
            violations: 0,
        }
    }
    /// Disconnect the aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Raise a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Signal { bank, bits } if bank < 11 => {
                self.regs[r::IRQ_STATUS.offset / 4 + bank] |= u32::from(bits);
            }
            Fault::Signal { .. } => {}
            Fault::DeadRefgen => self.dead = true,
            Fault::Ignore(reg) => self.ignored = Some(reg),
            Fault::Recover => {
                self.dead = false;
                self.ignored = None;
            }
        }
    }
    /// Any dword.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    fn lane(&self, bank: usize, offset: usize) -> u32 {
        self.regs[(bank * 0x200 + offset) / 4]
    }
    /// Lanes programmed before their front end settled, resets too short.
    #[must_use]
    pub const fn violations(&self) -> usize {
        self.violations
    }

    /// Would the receiver take data from this link?
    #[must_use]
    pub fn accepts(&self, link: Link, settle: u16) -> bool {
        let mode = self.word(r::CMN_CTRL0);
        if !self.presence.is_present()
            || self.violations != 0
            || self.word(r::CMN_CTRL6) != 1
            || self.word(r::CMN_CTRL7) != 0x7a
        {
            return false;
        }
        let on = self.word(r::LANE_ENABLE);
        let lanes = link.lanes();
        (0..4usize)
            .filter(|i| lanes.mask() & (1 << i) != 0)
            .all(|i| {
                match lanes.phy() {
                    Phy::Dphy => {
                        let n = i * 2;
                        // The shared mode feeds lane 2 from lane 3.
                        let second = mode == 0 && lanes.mask() & 1 == 0 && lanes.mask() & 2 == 0;
                        let clock = if second { 6 } else { 7 };
                        let select = if second { 0x0e } else { 4 };
                        matches!(mode, 0 | 2)
                            && self.word(r::CMN_CTRL35) == 0
                            && on & (1 << n) != 0
                            && on & (1 << clock) != 0
                            && self.lane(n, 0) == 0x8c
                            && self.lane(n, 0x38) == 0xfe
                            && self.lane(n, 0x28) == if second { 0x0a } else { 0 }
                            && self.lane(clock, 0) == 0x80
                            && self.lane(clock, 0x28) == select
                            && [n, clock].into_iter().all(|b| {
                                self.lane(b, 0x08) == u32::from(settle)
                                    && self.lane(b, 0x10) == 0x52
                            })
                    }
                    Phy::Cphy => {
                        let n = i * 2 + 1;
                        let count = self.lane(n, 0x0c) | (self.lane(n, 0x08) << 8);
                        mode == 0x0e
                            && self.word(r::CMN_CTRL35) == 0x0e
                            && on & (1 << n) != 0
                            && self.lane(n, 0xf0) == 0xef
                            && self.lane(n, 0x78) != 0
                            && count == u32::from(settle)
                    }
                }
            })
    }

    fn control(&mut self, now: Instant, v: u32) {
        if v & 1 != 0 {
            self.regs[..0x400].fill(0);
            self.powered = [None; 8];
            self.asserted = Some(now);
        } else if let Some(at) = self.asserted
            && now.since(at) < self.cfg.reset
        {
            self.violations += 1;
        }
    }
    fn lane_write(&mut self, now: Instant, off: usize, v: u32) {
        let (bank, word) = (off / 0x200, off % 0x200);
        let trio = bank % 2 == 1 && bank != 7;
        let power = if trio { 0xf0 } else { 0x94 };
        if word == power && v != 0 {
            // The skew word reuses the power register after settling.
            if self.powered[bank].is_none() {
                self.powered[bank] = Some(now);
            }
            return;
        }
        let digital = word < 0x90 || word == 0x110;
        if digital && self.powered[bank].is_none_or(|at| now.since(at) < self.cfg.analogue) {
            self.violations += 1;
        }
    }
}

impl DwordRegs for V24Model {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        if off == r::REFGEN_STATUS.offset {
            let up = !self.dead
                && self
                    .asserted
                    .is_some_and(|at| cx.now().since(at) >= self.cfg.refgen);
            return u32::from(up) << 7;
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if self.ignored.is_some_and(|reg| reg.offset == off) {
            return;
        }
        let now = cx.now();
        if off == r::CMN_CTRL0.offset {
            self.control(now, v);
        } else if off < 0x1000 {
            self.lane_write(now, off, v);
        } else if off == r::GLOBAL_IRQ_CMD.offset && v == 0 && self.word(r::GLOBAL_IRQ_CMD) == 1 {
            for i in 0..11 {
                let bits = core::mem::take(&mut self.regs[r::IRQ_CLEAR.offset / 4 + i]);
                self.regs[r::IRQ_STATUS.offset / 4 + i] &= !bits;
            }
        }
        self.regs[off / 4] = v;
    }
}

impl Device for V24Model {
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
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (0..11)
                .any(|i| self.word(r::IRQ_MASK.at(i, 4)) & self.word(r::IRQ_STATUS.at(i, 4)) != 0)
    }
}
