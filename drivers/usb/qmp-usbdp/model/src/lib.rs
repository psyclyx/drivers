//! QMP v3 model. The shared reset domain, clock votes, USB PCS wake
//! latch and DP PLL/PHY have separate state. Readiness follows simulated
//! time and successful transitions through the expected states.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, Reg, time::us};
use qmp_usbdp::{Clocks, Layout, Orientation, Resource, regs as r};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};

/// Timings and initial lane owner.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// PHY version.
    pub layout: Layout,
    /// USB PCS start delay.
    pub usb: Duration,
    /// DP common PLL start delay.
    pub pll: Duration,
    /// DP port readiness after each CFG edge.
    pub dp: Duration,
    /// Minimum DP retrigger pulse.
    pub retrigger: Duration,
    /// Simulate a display controlled by another driver.
    pub external: Option<Orientation>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            layout: Layout::V3,
            usb: us(8),
            pll: us(200),
            dp: us(250),
            retrigger: us(2_000),
            external: None,
        }
    }
}

/// Failure modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// USB PHYSTATUS stays high.
    UsbStuck,
    /// DP common block fails to acquire.
    PllStuck,
    /// The port never reaches ready.
    DpStuck,
    /// Initial DP ready is followed by a failed retrigger.
    DpRelock,
    /// Decline one matching resource change.
    Refuse(Resource, bool),
}

/// Dual-protocol PHY.
pub struct QmpModel {
    cfg: ModelConfig,
    presence: Presence,
    words: Vec<u32>,
    votes: Vec<Resource>,
    history: Vec<(Resource, bool)>,
    reset: u8,
    dp_clocks: Option<Clocks>,
    usb: Option<Instant>,
    dp_pll: Option<Instant>,
    dp: Option<Instant>,
    pulse: Option<Instant>,
    sequence: u32,
    violations: usize,
    irq: u32,
    clear: bool,
    fault: Option<Fault>,
    domain: bool,
    peer: bool,
}

impl QmpModel {
    /// Power-on state or a pre-existing DP session.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut words = vec![0; r::SIZE / 4];
        words[r::DP_COM_SW_RESET.offset / 4] = 1;
        words[cfg.layout.sw_reset.offset / 4] = 1;
        words[cfg.layout.clamp.offset / 4] = 1;
        if let Some(orientation) = cfg.external {
            words[r::DP_COM_POWER_DOWN_CTRL.offset / 4] = 1;
            words[r::DP_COM_SW_RESET.offset / 4] = 0;
            words[r::DP_COM_PHY_MODE_CTRL.offset / 4] = 3;
            words[r::DP_COM_TYPEC_CTRL.offset / 4] = if orientation == Orientation::Normal {
                2
            } else {
                3
            };
        }
        Self {
            cfg,
            presence: Presence::new(r::SIZE),
            words,
            votes: Vec::new(),
            history: Vec::new(),
            reset: 0,
            dp_clocks: None,
            usb: None,
            dp_pll: None,
            dp: None,
            pulse: None,
            sequence: 0,
            violations: 0,
            irq: 0,
            clear: false,
            fault: None,
            domain: !cfg.layout.domain,
            peer: false,
        }
    }
    /// Another client's votes keep the PHY and its common block powered.
    pub const fn power_peer(&mut self, on: bool) {
        self.peer = on;
    }
    /// The common block lets the DP half run: powered, out of reset and
    /// routed to it.
    pub fn dp_usable(&self) -> bool {
        self.reset & 1 == 0
            && self.word(r::DP_COM_POWER_DOWN_CTRL) & 1 != 0
            && self.word(r::DP_COM_SW_RESET) & 1 == 0
            && self.word(r::DP_COM_PHY_MODE_CTRL) & 2 != 0
            && self.word(r::DP_COM_RESET_OVRD_CTRL).trailing_zeros() >= 2
    }
    /// The same for the USB half.
    pub fn usb_usable(&self) -> bool {
        self.reset & 1 == 0
            && self.word(r::DP_COM_POWER_DOWN_CTRL) & 1 != 0
            && self.word(r::DP_COM_SW_RESET) & 1 == 0
            && self.word(r::DP_COM_PHY_MODE_CTRL) & 1 != 0
            && self.word(r::DP_COM_RESET_OVRD_CTRL) & 0xc == 0
    }
    /// Lane swap by the port select, bit 0.
    pub fn flipped(&self) -> bool {
        self.word(r::DP_COM_TYPEC_CTRL) & 1 != 0
    }
    /// The USB PCS is running.
    pub const fn usb_running(&self) -> bool {
        self.usb.is_some()
    }
    /// Reset the USB half to its power-on values.
    fn reset_usb(&mut self) {
        let end = if self.cfg.layout.domain {
            0x2200
        } else {
            0x2000
        };
        self.usb = None;
        self.words[0x1000 / 4..end / 4].fill(0);
        self.words[self.cfg.layout.sw_reset.offset / 4] = 1;
        self.words[self.cfg.layout.clamp.offset / 4] = 1;
    }

    /// Physical properties.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Register sequence or power violations.
    pub const fn violations(&self) -> usize {
        self.violations
    }
    /// Active base resources in enable order.
    pub fn votes(&self) -> &[Resource] {
        &self.votes
    }
    /// A resource is currently asserted, including resets and DP clocks.
    pub fn held(&self, resource: Resource) -> bool {
        match resource {
            Resource::GlobalReset => self.reset & 1 != 0,
            Resource::UsbReset => self.reset & 2 != 0,
            Resource::DpClocks(clocks) => self.dp_clocks == Some(clocks),
            Resource::Domain => self.domain && self.cfg.layout.domain,
            _ => self.votes.contains(&resource),
        }
    }
    /// Accepted resource transitions.
    pub fn history(&self) -> &[(Resource, bool)] {
        &self.history
    }
    /// Active link/pixel clock vote.
    pub const fn clocks(&self) -> Option<Clocks> {
        self.dp_clocks
    }
    /// Inject a fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Permit progress again.
    pub fn clear_faults(&mut self) {
        self.fault = None;
    }
    /// Remove the MMIO device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Simulate an LFPS burst or a change of termination.
    pub fn wake(&mut self, lfps: bool) {
        let ctrl = self.word(self.cfg.layout.autonomous);
        if self.word(self.cfg.layout.clamp) & 1 != 0 || self.votes.len() < 2 {
            return;
        }
        if lfps && ctrl & 2 != 0 {
            self.irq |= 2;
        }
        if !lfps && ctrl & 1 != 0 {
            self.irq |= 1;
        }
    }

    fn word(&self, reg: Reg<u32>) -> u32 {
        self.words[reg.offset / 4]
    }

    /// Apply a power vote. Detect bad ordering and global resets of a
    /// partner's live DP link independently of register programming.
    pub fn resource(&mut self, res: Resource, on: bool) -> bool {
        use Resource::{
            Aux, CfgAhb, ComAux, Core, Domain, DpClocks, GlobalReset, Pipe, PipeMux, RefClk,
            RefClkSrc, UsbReset, Vdd,
        };
        if self.fault == Some(Fault::Refuse(res, on)) {
            self.fault = None;
            return false;
        }
        self.history.push((res, on));
        match res {
            GlobalReset | UsbReset => {
                if self.votes.len() != 9 {
                    self.violations += 1;
                }
                if res == GlobalReset && self.cfg.external.is_some() {
                    self.violations += 1;
                }
                let bit = if res == GlobalReset { 1 } else { 2 };
                if on {
                    self.reset |= bit;
                    self.reset_usb();
                    if res == GlobalReset {
                        self.words[..0x1000 / 4].fill(0);
                        self.words[r::DP_COM_SW_RESET.offset / 4] = 1;
                        self.dp_pll = None;
                        self.dp = None;
                        self.sequence = 0;
                    }
                } else {
                    if self.reset & bit == 0 || (bit == 1 && self.reset & 2 != 0) {
                        self.violations += 1;
                    }
                    self.reset &= !bit;
                }
            }
            DpClocks(clocks) => {
                if on {
                    if self.dp_clocks.is_some()
                        || self.votes.len() != 9
                        || self.word(r::DP_PHY_VCO_DIV) != u32::from(clocks.div)
                    {
                        self.violations += 1;
                    }
                    self.dp_clocks = Some(clocks);
                } else if self.dp_clocks.take() != Some(clocks) {
                    self.violations += 1;
                }
            }
            Domain => {
                // First on, last off. Rails may stay up across a suspend.
                if !self.cfg.layout.domain
                    || self.domain == on
                    || self.votes.len() > 2
                    || self.reset != 0
                {
                    self.violations += 1;
                }
                self.domain = on;
            }
            _ => {
                if !self.domain {
                    self.violations += 1;
                }
                let order = [
                    Vdd, Core, RefClkSrc, RefClk, ComAux, Aux, CfgAhb, PipeMux, Pipe,
                ];
                if on {
                    if order.get(self.votes.len()) != Some(&res) {
                        self.violations += 1;
                    }
                    self.votes.push(res);
                } else if self.votes.pop() != Some(res)
                    || self.reset != 0
                    || self.dp_clocks.is_some()
                {
                    self.violations += 1;
                }
            }
        }
        true
    }

    fn accessible(&mut self, offset: usize) -> bool {
        let shared = self.peer && offset < 0x1000;
        if self.reset != 0 || !shared && (self.votes.len() != 9 || !self.domain) {
            self.violations += 1;
            false
        } else {
            true
        }
    }

    fn usb_start(&mut self, now: Instant) {
        if self.word(self.cfg.layout.power_down) & 1 == 0
            || self.word(self.cfg.layout.sw_reset) & 1 != 0
            || self.word(self.cfg.layout.start) & 3 != 3
        {
            self.usb = None;
        } else if self.usb_usable() {
            self.usb = Some(now + self.cfg.usb);
        } else {
            self.violations += 1;
        }
    }

    fn dp_clock_valid(&self) -> bool {
        let Some(clocks) = self.dp_clocks else {
            return false;
        };
        let tuple = (
            self.word(r::DP_COM_HSCLK_SEL),
            self.word(r::DP_COM_LOCK_CMP1_MODE0),
            self.word(r::DP_COM_LOCK_CMP2_MODE0),
            self.word(r::DP_PHY_VCO_DIV),
        );
        let want = match clocks.link {
            162_000_000 => (12, 111, 8, 1),
            270_000_000 => (4, 15, 14, 1),
            540_000_000 => (0, 31, 28, 2),
            810_000_000 => (3, 47, 42, 0),
            _ => return false,
        };
        tuple == want
            && self.word(r::DP_PHY_TX0_TX1_LANE_CTL) == 5
            && self.word(r::DP_PHY_TX2_TX3_LANE_CTL) == 5
    }

    fn dp_reset(&mut self, now: Instant) {
        if self.sequence == 0x0105_0109
            && self.word(r::DP_COM_PHY_MODE_CTRL) & 2 != 0
            && self.word(r::DP_COM_RESET_OVRD_CTRL).trailing_zeros() >= 2
            && self.dp_clock_valid()
        {
            self.dp_pll = Some(now + self.cfg.pll);
        } else {
            self.violations += 1;
        }
    }

    fn dp_cfg(&mut self, now: Instant, value: u32) {
        self.sequence = (self.sequence << 8) | (value & 0xff);
        if value == 0x18 {
            self.dp = None;
            self.pulse = Some(now);
        }
        if value == 0x19 {
            if self.dp_pll.is_none_or(|at| now < at) {
                self.violations += 1;
                return;
            }
            if let Some(pulse) = self.pulse.take() {
                if now.since(pulse) < self.cfg.retrigger {
                    self.violations += 1;
                    return;
                }
                if self.fault == Some(Fault::DpRelock) {
                    return;
                }
            }
            self.dp = Some(now + self.cfg.dp);
        }
    }
}

impl DwordRegs for QmpModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let now = cx.now();
        if offset == self.cfg.layout.status.offset {
            return if self.usb.is_none_or(|at| now < at) || self.fault == Some(Fault::UsbStuck) {
                0x40
            } else {
                0
            };
        }
        if offset == r::DP_COM_C_READY_STATUS.offset {
            return u32::from(
                self.dp_pll.is_some_and(|at| now >= at) && self.fault != Some(Fault::PllStuck),
            );
        }
        if offset == r::DP_PHY_STATUS.offset {
            return u32::from(
                self.dp.is_some_and(|at| now >= at) && self.fault != Some(Fault::DpStuck),
            ) << 1;
        }
        if offset == self.cfg.layout.wake_status.offset {
            return self.irq;
        }
        self.words[offset / 4]
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let end = if self.cfg.layout.domain {
            0x2200
        } else {
            0x2000
        };
        if self.cfg.external.is_some() && !(0x1000..end).contains(&offset) {
            self.violations += 1;
        }
        self.words[offset / 4] = value;
        let now = cx.now();
        if [
            self.cfg.layout.sw_reset.offset,
            self.cfg.layout.start.offset,
            self.cfg.layout.power_down.offset,
        ]
        .contains(&offset)
        {
            self.usb_start(now);
        }
        if offset < r::DP_COM_RESET_OVRD_CTRL.offset + 4 && !self.usb_usable() {
            self.usb = None;
        }
        if offset == self.cfg.layout.wake_clear.offset {
            if value == 1 {
                self.clear = true;
            } else if value == 0 && self.clear {
                self.irq = 0;
                self.clear = false;
            }
        }
        if offset == r::DP_PHY_CFG.offset {
            self.dp_cfg(now, value);
        }
        if offset == r::DP_COM_RESETSM_CNTRL.offset && value == 0x20 {
            self.dp_reset(now);
        }
        if offset == r::DP_PHY_PD_CTL.offset && value == 2 {
            self.dp = None;
            self.dp_pll = None;
            self.pulse = None;
        }
    }
}

impl Device for QmpModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if !self.accessible(offset) {
            return width.mask();
        }
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if self.presence.accepts(offset, width) && self.accessible(offset) {
            self.write_dwords(cx, offset, width, value);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.irq != 0
    }
}

/// Model callback for the external power domain.
pub fn resources(s: &Sim<QmpModel>) -> impl AsyncFnMut(Resource, bool) -> bool {
    async move |r, on| s.with_device(|m, _| m.resource(r, on))
}
