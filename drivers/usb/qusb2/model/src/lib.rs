//! Executable QUSB2 v2 model for power sequencing, calibration, suspend,
//! resume and D+ drive. External rail/clock/reset effects share the same
//! virtual clock as the MMIO window via [`resources`].
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use qusb2::{Resource, regs as r};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// PHY timing requirements.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Minimum reset pulse.
    pub reset: Duration,
    /// Time to complete initial calibration.
    pub calibration: Duration,
    /// Time to regain PLL lock after an override pulse.
    pub relock: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            reset: us(100),
            calibration: us(125),
            relock: us(15),
        }
    }
}

/// Model-level failure modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// PLL refuses to lock even when reset.
    PllStuck,
    /// Lose the current lock until reset.
    LoseLock,
    /// Reject the next matching vote, leaving the resource unchanged.
    Refuse(Resource, bool),
}

/// QUSB2 v2 analogue and control blocks.
pub struct Qusb2Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: [u32; r::SIZE / 4],
    votes: Vec<Resource>,
    transitions: Vec<(Resource, bool)>,
    bad: usize,
    reset: Option<Instant>,
    reset_pll: Option<Instant>,
    locked_at: Option<Instant>,
    stuck: bool,
    refuse: Option<(Resource, bool)>,
    test1: Option<Instant>,
    lines: u8,
    pulse_at: Option<Instant>,
    pulse: Option<Duration>,
}

impl Qusb2Model {
    /// Reset values with rails down.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; r::SIZE / 4];
        regs[r::PWR_CTRL1.offset / 4] = 1;
        Self {
            cfg,
            presence: Presence::new(r::SIZE),
            regs,
            votes: Vec::new(),
            transitions: Vec::new(),
            bad: 0,
            reset: None,
            reset_pll: None,
            locked_at: None,
            stuck: false,
            refuse: None,
            test1: None,
            lines: 0,
            pulse_at: None,
            pulse: None,
        }
    }
    /// Configuration of this instance.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Device failure injection.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::PllStuck => self.stuck = true,
            Fault::LoseLock => self.locked_at = None,
            Fault::Refuse(resource, on) => self.refuse = Some((resource, on)),
        }
    }
    /// Permit lock and resource changes again.
    pub fn clear_faults(&mut self) {
        self.stuck = false;
        self.refuse = None;
    }
    /// Device removal. Reads return all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Current reset output level.
    pub const fn reset_asserted(&self) -> bool {
        self.reset.is_some()
    }
    /// Outstanding votes in order.
    pub fn votes(&self) -> &[Resource] {
        &self.votes
    }
    /// Successful votes including reset pulses.
    pub fn transitions(&self) -> &[(Resource, bool)] {
        &self.transitions
    }
    /// Out-of-order power changes, accesses with gated clocks or short strobes.
    pub const fn violations(&self) -> usize {
        self.bad
    }
    /// Most recent completed D+ drive duration.
    pub const fn pulse(&self) -> Option<Duration> {
        self.pulse
    }
    /// Supply the line levels to the always-on wake comparators.
    pub fn set_lines(&mut self, dp: bool, dm: bool) {
        self.lines = u8::from(dp) | (u8::from(dm) << 1);
    }
    /// Change a regulator, clock vote or reset pin.
    pub fn resource(&mut self, now: Instant, r: Resource, on: bool) -> bool {
        use Resource::{CfgAhb, PhyReset, RefClk, RefClkSrc, Refgen, Vdd, Vdda18, Vdda33};
        if self.refuse == Some((r, on)) {
            self.refuse = None;
            return false;
        }
        let order = [Vdd, Vdda18, Vdda33, Refgen, RefClkSrc, RefClk, CfgAhb];
        if r == PhyReset {
            if self.votes.len() < 4 {
                self.bad += 1;
            }
            if on {
                self.reset = Some(now);
                self.regs.fill(0);
                self.regs[r::PWR_CTRL1.offset / 4] = 1;
                self.locked_at = None;
                self.reset_pll = None;
                self.pulse_at = None;
                self.test1 = None;
            } else if self
                .reset
                .take()
                .is_none_or(|t| now.since(t) < self.cfg.reset)
            {
                self.bad += 1;
            }
        } else if on {
            if order.get(self.votes.len()) != Some(&r) {
                self.bad += 1;
            }
            self.votes.push(r);
        } else {
            if self.votes.pop() != Some(r) {
                self.bad += 1;
            }
            if self.votes.len() < 4 {
                self.locked_at = None;
            }
        }
        self.transitions.push((r, on));
        true
    }
    fn accessible(&mut self) -> bool {
        if self.votes.len() == 7 && self.reset.is_none() {
            true
        } else {
            self.bad += 1;
            false
        }
    }
}

impl DwordRegs for Qusb2Model {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let locked = self.locked_at.is_some_and(|at| cx.now() >= at) && !self.stuck;
        if offset == r::PLL_COMMON_STATUS_ONE.offset {
            u32::from(locked)
        } else if offset == r::STAT5.offset {
            u32::from(locked && self.regs[r::DEBUG_CTRL2.offset / 4] == 4)
        } else {
            self.regs[offset / 4]
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let old = core::mem::replace(&mut self.regs[offset / 4], value);
        let now = cx.now();
        if offset == r::PWR_CTRL1.offset {
            if value & 1 != 0 {
                self.locked_at = None;
            } else if old & 1 != 0 {
                self.locked_at = Some(now + self.cfg.calibration);
            }
        } else if offset == r::PLL_CORE_INPUT_OVERRIDE.offset {
            if value & 0x60 == 0x60 {
                self.locked_at = None;
                self.reset_pll = Some(now);
            } else if value == 0x10
                && self
                    .reset_pll
                    .take()
                    .is_some_and(|t| now.since(t) >= us(10))
            {
                self.locked_at = Some(now + self.cfg.relock);
            }
        } else if offset == r::TEST1.offset {
            if value == 0x91 {
                self.test1 = Some(now);
            }
            if value == 0x90 && self.test1.take().is_none_or(|t| now.since(t) < us(10)) {
                self.bad += 1;
            }
        } else if offset == r::INTR_CTRL.offset {
            if value & 1 != 0 && self.regs[r::DEBUG_CTRL3.offset / 4] & 0xd1 == 0xd1 {
                if self.regs[r::DEBUG_CTRL4.offset / 4] & 0xc != 8
                    || self.regs[r::PWR_CTRL1.offset / 4] & 3 != 2
                {
                    self.bad += 1;
                }
                self.pulse_at = Some(now);
            } else if let Some(start) = self.pulse_at.take() {
                self.pulse = Some(now.since(start));
            }
        }
    }
}

impl Device for Qusb2Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if !self.accessible() {
            return width.mask();
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) && self.accessible() {
            self.write_dwords(cx, offset, width, value);
        }
    }
    fn irq_asserted(&self) -> bool {
        let ctrl = self.regs[r::INTR_CTRL.offset / 4] as u8;
        self.presence.is_present()
            && self.votes.len() >= 4
            && (ctrl & 3 & !(self.lines ^ (ctrl >> 3))) != 0
    }
}

/// External effects for this instance, suitable for all control methods.
pub fn resources(sim: &Sim<Qusb2Model>) -> impl AsyncFnMut(Resource, bool) -> bool {
    async move |resource, on| sim.with_device(|m, cx| m.resource(cx.now(), resource, on))
}
