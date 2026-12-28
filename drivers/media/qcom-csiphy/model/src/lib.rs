//! CSI PHY v1.2.5 model. Decodes each enabled digital and analogue
//! bank, checks reset timing and models staged IRQ acknowledgement.
//! It does not reproduce waveform propagation or analogue lock.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod secure;
pub mod v24;
use core::time::Duration;
use csi2::{Link, Phy};
use hw::{Instant, Reg, time::us};
use qcom_csiphy::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated aperture.
pub const SIZE: usize = 0x1000;
/// Hardware delay constraints.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Time after clearing lane enable before common reset.
    pub drain: Duration,
    /// Reset pulse minimum.
    pub reset: Duration,
    /// Time after final divider configuration before unmasking status.
    pub tune: Duration,
    /// Delay in propagation of the enable register.
    pub propagation: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            drain: us(5),
            reset: us(1),
            tune: us(10),
            propagation: Duration::ZERO,
        }
    }
}

/// Device-side interventions.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Raise one or more status bits.
    Signal {
        /// Bank from 0 through 10.
        bank: usize,
        /// Bits to latch.
        bits: u8,
    },
    /// Replace the active lane register without a bus access.
    Override(u8),
    /// Ignore writes to a configuration register.
    Ignore(Reg<u32>),
    /// Clear the persistent write fault.
    Recover,
}

/// Register and timing model.
pub struct PhyModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    ignored: Option<Reg<u32>>,
    changing: Option<(Instant, u8)>,
    disabled: Option<Instant>,
    pulse: Option<Instant>,
    tuned: Option<Instant>,
    violations: usize,
    clears: usize,
    resets: usize,
}
impl PhyModel {
    /// Disabled, all banks clear.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            ignored: None,
            changing: None,
            disabled: None,
            pulse: None,
            tuned: None,
            violations: 0,
            clears: 0,
            resets: 0,
        }
    }
    /// Hardware timing constraints.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Disconnect the register aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Raise a fault or status.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Signal { bank, bits } if bank < 11 => {
                self.regs[r::IRQ_STATUS.offset / 4 + bank] |= u32::from(bits);
            }
            Fault::Signal { .. } => {}
            Fault::Override(bits) => {
                self.changing = None;
                self.regs[r::LANE_ENABLE.offset / 4] = u32::from(bits);
            }
            Fault::Ignore(reg) => self.ignored = Some(reg),
            Fault::Recover => self.ignored = None,
        }
    }
    /// Inspect any dword by name.
    #[must_use]
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// Number of completed IRQ clear pulses.
    #[must_use]
    pub const fn clears(&self) -> usize {
        self.clears
    }
    /// Complete reset cycles.
    #[must_use]
    pub const fn resets(&self) -> usize {
        self.resets
    }
    /// Pulse, drain and tuning violations.
    #[must_use]
    pub const fn violations(&self) -> usize {
        self.violations
    }

    /// Decode live lane state and check whether a source could send
    /// data. Caller timing and expected settle count are independent.
    #[must_use]
    pub fn accepts(&self, link: Link, settle: u16) -> bool {
        if !self.presence.is_present()
            || self.pulse.is_some()
            || self.violations != 0
            || self.word(r::CMN_CTRL6) != 1
            || self.word(r::CMN_CTRL7) != 0x52
        {
            return false;
        }
        let active = self.word(r::LANE_ENABLE);
        let mode = self.word(r::CMN_CTRL0);
        let lanes = link.lanes();
        for i in 0..4 {
            if lanes.mask() & (1 << i) == 0 {
                continue;
            }
            match lanes.phy() {
                Phy::Dphy => {
                    let n = i * 2;
                    let alt = mode == 0 && i == 2;
                    let clock = if alt { 6 } else { 7 };
                    let want = (1 << clock) | (1 << n);
                    if !matches!(mode, 0 | 2)
                        || (mode == 0 && i == 3)
                        || active & want != want
                        || self.word(r::LANE_CFG0.at(n, 0x100)) != 0x91
                        || self.word(r::LANE_CFG0.at(clock, 0x100)) != 0x80
                        || self.word(r::LANE_CFG3.at(clock, 0x100)) != 0xff
                    {
                        return false;
                    }
                    for b in [n, clock] {
                        if self.word(r::LANE_CFG2.at(b, 0x100)) != u32::from(settle)
                            || self.word(r::LANE_CFG4.at(b, 0x100)) != 0x52
                            || self.word(r::ANA_CFG1.at(b, 0x80)) != 7
                        {
                            return false;
                        }
                    }
                    if alt
                        && (self.word(r::LANE_CFG10.at(n, 0x100)) != 10
                            || self.word(r::LANE_CFG10.at(clock, 0x100)) != 14)
                    {
                        return false;
                    }
                }
                Phy::Cphy => {
                    let n = i * 2 + 1;
                    let count = self.word(r::LANE_CFG3.at(n, 0x100))
                        | (self.word(r::LANE_CFG2.at(n, 0x100)) << 8);
                    let divider = match link.rate() {
                        1..=2_500_000_000 => 3,
                        2_500_000_001..=3_500_000_000 => 2,
                        3_500_000_001..=4_500_000_000 => 1,
                        _ => return false,
                    };
                    if mode != 14
                        || active & (1 << n) == 0
                        || count != u32::from(settle)
                        || self.word(r::ANA_CFG13.at(n, 0x80)) != divider
                        || self.word(r::LANE_CFG17.at(n, 0x100))
                            != if divider == 3 { 0x22 } else { 0xb2 }
                    {
                        return false;
                    }
                    if divider != 3
                        && (self.word(r::ANA_CFG2.at(n, 0x80)) != 5
                            || self.word(r::ANA_CFG0.at(n, 0x80)) != 0x60)
                    {
                        return false;
                    }
                }
            }
        }
        true
    }

    fn change(&mut self, at: Instant, bits: u8) {
        self.regs[r::LANE_ENABLE.offset / 4] = u32::from(bits);
        self.disabled = (bits == 0).then_some(at);
        self.changing = None;
    }
    fn command(&mut self, now: Instant, v: u32) {
        if v & 1 != 0 {
            if v == 1 && self.disabled.is_none_or(|d| now.since(d) < self.cfg.drain) {
                self.violations += 1;
            }
            self.pulse = Some(now);
        } else if let Some(high) = self.pulse.take() {
            if now.since(high) < self.cfg.reset {
                self.violations += 1;
            }
            if v == 0 {
                self.regs[..r::CMN_CTRL0.offset / 4].fill(0);
                self.regs[r::ANA_CFG0.offset / 4..].fill(0);
                self.tuned = None;
                self.resets += 1;
            }
        }
    }
    fn commit(&mut self) {
        for i in 0..11 {
            let clear = r::IRQ_CLEAR.offset / 4 + i;
            let bits = core::mem::take(&mut self.regs[clear]);
            self.regs[r::IRQ_STATUS.offset / 4 + i] &= !bits;
        }
        self.clears += 1;
    }
}
impl DwordRegs for PhyModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if self.ignored.is_some_and(|r| r.offset == off) {
            return;
        }
        let now = cx.now();
        if off == r::LANE_ENABLE.offset {
            if self.cfg.propagation.is_zero() {
                self.change(now, v as u8);
            } else if self.word(r::LANE_ENABLE) != v {
                self.changing = Some((now + self.cfg.propagation, v as u8));
            } else {
                self.change(now, v as u8);
            }
            return;
        }
        if off == r::CMN_CTRL0.offset {
            self.command(now, v);
        }
        if off == r::GLOBAL_IRQ_CMD.offset && v == 0 && self.word(r::GLOBAL_IRQ_CMD) == 1 {
            self.commit();
        }
        if (r::IRQ_MASK.offset..r::IRQ_CLEAR.offset).contains(&off)
            && v != 0
            && self.tuned.is_some_and(|t| now.since(t) < self.cfg.tune)
        {
            self.violations += 1;
        }
        if [1, 3, 5]
            .iter()
            .any(|&i| off == r::ANA_CFG13.at(i, 0x80).offset)
            && self.regs[off / 4] != 0
        {
            self.tuned = Some(now);
        }
        self.regs[off / 4] = v;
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
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let (at, bits) = self.changing?;
        if cx.now() < at {
            return Some(at);
        }
        self.change(at, bits);
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (0..11)
                .any(|i| self.word(r::IRQ_MASK.at(i, 4)) & self.word(r::IRQ_STATUS.at(i, 4)) != 0)
    }
}
