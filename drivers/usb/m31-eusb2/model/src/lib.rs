//! Executable M31 eUSB2 wrapper with its supplies, repeater and debugger.
//! The callback from [`resources`] shares the MMIO window's virtual clock.
//! Register reset values are the model's own.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use m31_eusb2::{Reference, Resource, regs as r};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Timing and board of this instance.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Rate of the reference clock.
    pub reference: Reference,
    /// Minimum reset pulse.
    pub reset: Duration,
    /// Time from the reference clock to usable PLL outputs.
    pub clocks: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            reference: Reference::Mhz19_2,
            reset: us(100),
            clocks: us(1500),
        }
    }
}

/// PHY, supplies, repeater and debugger enable.
pub struct M31Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: [u32; r::SIZE / 4],
    held: Vec<Resource>,
    transitions: Vec<(Resource, bool)>,
    violations: Vec<&'static str>,
    refuse: Option<(Resource, bool)>,
    clocked: Option<Instant>,
    reset: Option<Instant>,
    debugger: bool,
}

impl M31Model {
    /// Everything off.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(r::SIZE),
            regs: Self::reset_values(),
            held: Vec::new(),
            transitions: Vec::new(),
            violations: Vec::new(),
            refuse: None,
            clocked: None,
            reset: None,
            debugger: false,
        }
    }

    fn reset_values() -> [u32; r::SIZE / 4] {
        let mut regs = [0; r::SIZE / 4];
        regs[r::HS_PHY_CTRL_COMMON0.offset / 4] = r::SIDDQ;
        // Neighbouring fields a masked write must preserve.
        regs[r::XCFGI_39_32.offset / 4] = 0x5e;
        regs[r::XCFGI_71_64.offset / 4] = 0xa0;
        regs
    }

    /// Set the debugger's enable word, as a boot loader would.
    pub fn enable_debugger(&mut self, on: bool) {
        self.debugger = on;
    }

    /// The debugger's enable word.
    pub const fn debugger(&self) -> bool {
        self.debugger
    }

    /// The debugger is enabled, out of reset, powered and clocked.
    pub fn debugger_alive(&self) -> bool {
        self.debugger && self.powered() && self.clocked.is_some()
    }

    /// Refuse the next matching request.
    pub fn refuse(&mut self, resource: Resource, on: bool) {
        self.refuse = Some((resource, on));
    }

    /// Remove the PHY. Reads return all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// Resources held now, in request order.
    pub fn held(&self) -> &[Resource] {
        &self.held
    }

    /// Accepted changes in order.
    pub fn transitions(&self) -> &[(Resource, bool)] {
        &self.transitions
    }

    /// Ordering, timing and ownership mistakes.
    pub fn violations(&self) -> &[&'static str] {
        &self.violations
    }

    fn has(&self, resource: Resource) -> bool {
        self.held.contains(&resource)
    }

    fn powered(&self) -> bool {
        use Resource::{EudDetect, Refgen, Vdd, Vdda12};
        [Refgen, Vdd, Vdda12, EudDetect]
            .iter()
            .all(|&x| self.has(x))
    }

    fn reg(&self, reg: hw::Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }

    /// The PHY runs with its reference selection matching the clock.
    pub fn operational(&self) -> bool {
        let common = self.reg(r::HS_PHY_CTRL_COMMON0);
        self.powered()
            && self.has(Resource::Repeater)
            && self.clocked.is_some()
            && self.reset.is_none()
            && common & (r::PHY_ENABLE | r::SIDDQ | r::SIDDQ_SEL) == r::PHY_ENABLE | r::SIDDQ_SEL
            && common & r::FSEL == self.cfg.reference.step().value
            && self.reg(r::FSEL_SEL) & r::FSEL_FROM_REGISTER != 0
            && self.reg(r::UTMI_CTRL5) & r::POR == 0
            && self.reg(r::UTMI_CTRL0) & r::SLEEPM != 0
            && self.reg(r::HS_PHY_CTRL2) & r::USB2_SUSPEND_N_SEL == 0
            && self.reg(r::CFG0) & r::CMN_CTRL_OVERRIDE_EN == 0
    }

    fn check(&mut self, ok: bool, what: &'static str) {
        if !ok {
            self.violations.push(what);
        }
    }

    /// Apply one request. Repeating the current level is harmless.
    pub fn resource(&mut self, now: Instant, resource: Resource, on: bool) -> bool {
        use Resource::{
            DebuggerOff, EudDetect, PhyReset, RefClk, RefClkSrc, Refgen, Repeater, Vdd, Vdda12,
        };
        if self.refuse == Some((resource, on)) {
            self.refuse = None;
            return false;
        }
        if self.has(resource) == on {
            return true;
        }
        let clock = self.has(RefClkSrc) || self.has(RefClk);
        match (resource, on) {
            (Vdd, true) => self.check(self.has(Refgen), "vdd before refgen"),
            (Vdda12, true) => self.check(self.has(Vdd), "vdda12 before vdd"),
            (EudDetect, true) => self.check(
                self.has(Refgen) && self.has(Vdd) && self.has(Vdda12),
                "debugger out of reset without supplies",
            ),
            (Repeater, true) => self.check(self.powered(), "repeater before the PHY's supplies"),
            (RefClkSrc, true) => self.check(
                self.powered() && self.has(Repeater),
                "clock before supplies and repeater",
            ),
            (RefClk, true) => {
                self.check(self.has(RefClkSrc), "gate before its source");
                self.clocked = Some(now);
            }
            (RefClk, false) => self.clocked = None,
            (RefClkSrc, false) => self.check(!self.has(RefClk), "source before its gate"),
            (Refgen, false) => self.check(!clock, "refgen dropped under a clock"),
            (Vdda12, false) => self.check(
                !clock && !self.has(EudDetect),
                "vdda12 dropped under clock or debugger",
            ),
            (Vdd, false) => self.check(!self.has(Vdda12), "vdd dropped before vdda12"),
            (Repeater, false) => self.check(!self.has(Vdd), "repeater dropped before the PHY"),
            (PhyReset, true) => {
                self.check(!self.debugger, "reset of a PHY the debugger owns");
                self.check(self.clocked.is_some(), "reset without clocks");
                self.reset = Some(now);
                self.regs = Self::reset_values();
            }
            (PhyReset, false) => {
                let start = self.reset.take();
                self.check(
                    start.is_some_and(|t| now.since(t) >= self.cfg.reset),
                    "short reset",
                );
            }
            (DebuggerOff, _) => self.debugger = !on,
            _ => {}
        }
        if on {
            self.held.push(resource);
        } else {
            self.held.retain(|&x| x != resource);
        }
        if !self.has(Vdd) {
            self.regs = Self::reset_values();
        }
        self.transitions.push((resource, on));
        true
    }

    fn accessible(&mut self, now: Instant) -> bool {
        let settled = self
            .clocked
            .is_some_and(|t| now.since(t) >= self.cfg.clocks);
        self.check(settled, "access before the clocks settled");
        self.check(self.reset.is_none(), "access in reset");
        self.check(!self.debugger, "access to a PHY the debugger owns");
        settled && self.reset.is_none()
    }
}

impl DwordRegs for M31Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        self.regs[offset / 4]
    }

    fn write_dword(&mut self, _: &mut Ctx, offset: usize, value: u32) {
        if offset == r::UTMI_CTRL5.offset
            && self.reg(r::UTMI_CTRL5) & r::POR != 0
            && value & r::POR == 0
        {
            let common = self.reg(r::HS_PHY_CTRL_COMMON0);
            self.check(common & r::SIDDQ == 0, "left reset with analogue off");
            self.check(
                common & r::FSEL == self.cfg.reference.step().value,
                "left reset with the wrong reference",
            );
        }
        self.regs[offset / 4] = value;
    }
}

impl Device for M31Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(value) = self.presence.guard(offset, width) {
            return value;
        }
        if !self.accessible(cx.now()) {
            return width.mask();
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) && self.accessible(cx.now()) {
            self.write_dwords(cx, offset, width, value);
        }
    }

    fn irq_asserted(&self) -> bool {
        false
    }
}

/// The platform callback for this instance.
pub fn resources(sim: &Sim<M31Model>) -> impl AsyncFnMut(Resource, bool) -> bool {
    async move |resource, on| sim.with_device(|m, cx| m.resource(cx.now(), resource, on))
}
