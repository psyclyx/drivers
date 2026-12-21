//! Receiver slices, shared analog bias and reset state. A synthetic
//! aperture contains several independently addressed receiver windows.
//! No analog eye, PLL or bias-current simulation.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use csi2::{Link, Phy};
use exynos_csiphy::{Profile, regs as r};
use hw::{Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
mod trio;
pub use trio::TrioRole;

/// Bytes per synthetic receiver, large enough for sparse 5.1.
pub const STRIDE: usize = 0x2000;
/// Shared bias window after four receivers.
pub const BIAS: usize = 4 * STRIDE;
/// Separate active-low reset window.
pub const SYSREG: usize = BIAS + 0x1000;
/// Aperture size.
pub const SIZE: usize = SYSREG + 4;

/// Initial register contents and analog settling requirements.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Initial system register, including unrelated bits.
    pub reset_n: u32,
    /// Time after enabling a modern slice before it is usable.
    pub settle: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            reset_n: 0,
            settle: us(200),
        }
    }
}

/// Persistent write fault or explicit recovery.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Preserve old bits under a mask at one aligned aperture offset.
    Stuck(usize, u32),
    /// Restore normal writes.
    Recover,
}

/// A receiver with a register file and per-slice activation times.
pub struct PhyModel {
    cfg: ModelConfig,
    presence: Presence,
    words: Vec<u32>,
    enabled: [Option<Instant>; BIAS / 0x100],
    stuck: Option<(usize, u32)>,
    trio: trio::State,
}

impl PhyModel {
    /// Fresh receiver domain with lanes off.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut words = vec![0; SIZE / 4];
        words[SYSREG / 4] = cfg.reset_n;
        Self {
            cfg,
            presence: Presence::new(SIZE),
            words,
            enabled: [None; BIAS / 0x100],
            stuck: None,
            trio: trio::State::default(),
        }
    }
    /// Hardware parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove all windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Change fault state.
    pub fn inject(&mut self, f: Fault) {
        self.stuck = match f {
            Fault::Stuck(off, mask) => Some((off, mask)),
            Fault::Recover => None,
        };
    }
    /// Inspect a register relative to an aligned slice origin.
    #[must_use]
    pub fn word(&self, origin: usize, reg: Reg<u32>) -> u32 {
        self.words[(origin + reg.offset) / 4]
    }
    /// Time of the last enable on a 5.2 or later slice, if still enabled.
    #[must_use]
    pub fn enabled(&self, origin: usize) -> Option<Instant> {
        self.enabled.get(origin / 0x100).copied().flatten()
    }

    /// Check lane mode, clock and analog stabilization for one contiguous
    /// receiver. Caller supplies the physically wired SYSREG bit, if any.
    #[must_use]
    pub fn ready(
        &self,
        now: Instant,
        id: usize,
        profile: Profile,
        link: Link,
        reset: Option<u8>,
    ) -> bool {
        if id >= BIAS / STRIDE || !self.presence.is_present() || profile == Profile::External {
            return false;
        }
        if reset.is_some_and(|bit| bit >= 32 || self.word(SYSREG, r::RESET_N) & (1 << bit) == 0) {
            return false;
        }
        let lanes = link.lanes();
        let clock = lanes.phy() == Phy::Dphy;
        if !lanes.is_identity() {
            return false;
        }
        let base = id * STRIDE;
        if profile == Profile::D51 {
            return clock
                && self.word(base, r::LEGACY_CLK) == 2
                && self.word(base, r::LEGACY_TIME) & 255 == 1;
        }
        let (clk, data) = match profile {
            Profile::Gs54Split => (base + 0x200, base),
            Profile::D52 {
                stepping: 1 | 3, ..
            } => (base + 0x500, base),
            _ => (base, base + 0x100),
        };
        let delay = if matches!(profile, Profile::D52 { .. }) {
            Duration::ZERO
        } else {
            self.cfg.settle
        };
        let live = |off| self.enabled(off).is_some_and(|at| now >= at + delay);
        (!clock || live(clk))
            && (0..usize::from(lanes.count())).all(|i| {
                let off = data + 0x100 * i;
                live(off) && self.word(off, r::TIME1) == if clock { 3 } else { 0x34 }
            })
    }
}
impl DwordRegs for PhyModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.words[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let reset = self.word(SYSREG, r::RESET_N);
        let word = &mut self.words[off / 4];
        let mask = self.stuck.filter(|(o, _)| *o == off).map_or(0, |(_, m)| m);
        *word = (*word & mask) | (v & !mask);
        self.trio.write(off, *word, reset);
        if off < BIAS && off.is_multiple_of(0x100) {
            self.enabled[off / 0x100] = (*word & 1 != 0).then_some(cx.now());
        }
    }
}
impl Device for PhyModel {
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
        false
    }
}
