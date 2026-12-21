//! Executable Exynos USB, eUSB2 and DP combo PHY model. The six
//! windows occupy separate synthetic regions of the same simulator.
//! The CR port reacts to edges. SRAM readiness, wake handoff,
//! crossbar and lane-update completion are device effects.
#![forbid(unsafe_code)]
use core::time::Duration;
use exynos_usbdrd::{
    Line, Resource, Windows,
    regs::{blk as b, combo as c, eusb as e, tca as t},
};
use hw::{Instant, Mmio, Reg, Window, time::us};
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Synthetic BLKCON window.
pub const BLK: usize = 0;
/// Synthetic eUSB control window.
pub const EUSB: usize = 0x200;
/// Synthetic eUSB debug window.
pub const DEBUG: usize = 0x400;
/// Synthetic combo PHY window.
pub const COMBO: usize = 0x600;
/// Synthetic Type-C window.
pub const TCA: usize = 0xe00;
/// Synthetic DWC3 link window.
pub const LINK: usize = 0x1600;
/// End of the synthetic memory map.
pub const END: usize = LINK + 0x1_0000;

/// Map the six independently based IP windows into the virtual device.
pub fn windows<M: Mmio + Clone>(m: M) -> Windows<Window<M>> {
    Windows {
        blk: Window::new(m.clone(), BLK),
        eusb: Window::new(m.clone(), EUSB),
        debug: Window::new(m.clone(), DEBUG),
        combo: Window::new(m.clone(), COMBO),
        tca: Window::new(m.clone(), TCA),
        link: Window::new(m, LINK),
    }
}
/// Local vector number for each independently routed wake source.
#[must_use]
pub const fn vector(line: Line) -> u16 {
    match line {
        Line::Wake => 0,
        Line::Connection => 1,
        Line::SuperSpeed => 2,
    }
}
/// Provider for a controller in this simulator.
pub fn resources(sim: &Sim<PhyModel>) -> impl AsyncFnMut(Resource, bool) -> bool {
    async move |r, on| sim.with_device(|m, _| m.resource(r, on))
}
/// Timing and ID settings of a simulated PHY.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// CR clocks before initial SRAM readiness.
    pub sram: u32,
    /// CR clocks following external load completion.
    pub patch: u32,
    /// Receiver calibration after reset release.
    pub calibration: Duration,
    /// Time to complete a TCA request.
    pub crossbar: Duration,
    /// CR firmware ID.
    pub firmware: u16,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            sram: 10,
            patch: 8,
            calibration: us(150),
            crossbar: us(5),
            firmware: 0x1234,
        }
    }
}

/// Persistent hardware faults. Vote rejection is one-shot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Reject a specific resource request.
    Refuse(Resource, bool),
    /// Ignore writes to one synthetic register at a byte offset.
    Ignore(usize),
    /// CR ACK cannot drop.
    Idle,
    /// A particular CR access never completes.
    NoAck(u16),
    /// Initial SRAM readiness remains low.
    Sram,
    /// SRAM load not accepted.
    Patch,
    /// Receiver cannot calibrate.
    Calibration,
    /// Crossbar never completes.
    Crossbar,
    /// Crossbar reports a hardware timeout.
    Timeout,
    /// TX request held high.
    TxRequest,
    /// TX ACK never drops.
    TxAck,
    /// UTMI was active during suspend.
    Active,
    /// Disconnect at entry.
    Disconnect,
    /// Retention not reached.
    Retain,
    /// System valid request ignored.
    Restore,
    /// Link handoff ignored.
    Bypass,
    /// Completion bit stays low.
    Done,
    /// HS wake reports an error.
    WakeError,
}

const fn index<T>(base: usize, reg: Reg<T>) -> usize {
    (base + reg.offset) / 4
}
const CR: usize = index(COMBO, c::PHY_CR_PARA_CON0);
const RD: usize = index(COMBO, c::PHY_CR_PARA_CON1);
const WR: usize = index(COMBO, c::PHY_CR_PARA_CON2);
const SRAM: usize = index(COMBO, c::PHY_SRAM_CON);
const TX: usize = index(COMBO, c::DP_CONFIG12);
const T_STS: usize = index(TCA, t::INTR_STS);
const TCPC: usize = index(TCA, t::TCPC);
const EVENTS: usize = index(BLK, b::HSREWA_INT1_EVNT);
const MASKS: usize = index(BLK, b::HSREWA_INTR);
const ASSIST: usize = index(BLK, b::REWA_CTL);
const HANDOFF: usize = index(BLK, b::HSREWA_CTL);
const U3: usize = index(BLK, b::U3REWA_CTRL);

/// State of one shared PHY, including provider votes and observed errors.
pub struct PhyModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    cr: BTreeMap<u16, u16>,
    written: Vec<(u16, u16)>,
    resources: Vec<(Resource, bool)>,
    votes: u8,
    bad: usize,
    fault: Option<Fault>,
    sram: Option<u32>,
    rx: Option<Instant>,
    pending: Option<(u16, Option<u16>)>,
    switch: Option<Instant>,
    hs_irq: u32,
    link_pulse: Option<Instant>,
    iddq: Option<Instant>,
    rext: Option<Instant>,
    enabled: Option<Instant>,
}
impl PhyModel {
    /// Reset, before the first resource vote.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = vec![0; END / 4];
        regs[index(EUSB, e::TESTSE)] = 64;
        regs[index(EUSB, e::PLLCFG0)] = 3;
        regs[index(COMBO, c::PHY_CONFIG2)] = 1 << 24;
        regs[index(COMBO, c::PHY_RST_CTRL)] = 0x23;
        regs[index(BLK, b::VERSION)] = 0x0600_4342;
        regs[index(TCA, t::CTRLSYNCMODE_CFG0)] = 1 << 16;
        Self {
            cfg,
            presence: Presence::new(END),
            regs,
            cr: BTreeMap::from([(0x2011, cfg.firmware), (0x11f0, 0xffff), (0x12f0, 0xffff)]),
            written: Vec::new(),
            resources: Vec::new(),
            votes: 0,
            bad: 0,
            fault: None,
            sram: None,
            rx: None,
            pending: None,
            switch: None,
            hs_irq: 0,
            link_pulse: None,
            iddq: None,
            rext: None,
            enabled: None,
        }
    }
    /// Original settings.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Clear the injected fault.
    pub fn clear(&mut self) {
        self.fault = None;
    }
    /// Simulate physical removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Active provider votes.
    #[must_use]
    pub const fn votes(&self) -> u8 {
        self.votes
    }
    /// Completed provider transitions in order.
    #[must_use]
    pub fn transitions(&self) -> &[(Resource, bool)] {
        &self.resources
    }
    /// Timing, ownership and sequencing violations detected.
    #[must_use]
    pub const fn violations(&self) -> usize {
        self.bad
    }
    /// Snapshot one word in a synthetic region.
    #[must_use]
    pub fn get<T>(&self, base: usize, reg: Reg<T>) -> u32 {
        self.regs[index(base, reg)]
    }
    /// Force status or reset defaults.
    pub fn set<T>(&mut self, base: usize, reg: Reg<T>, value: u32) {
        self.regs[index(base, reg)] = value;
    }
    /// Last latched CR value at the address.
    #[must_use]
    pub fn cr(&self, addr: u16) -> u16 {
        self.cr.get(&addr).copied().unwrap_or(0)
    }
    /// Chronological CR writes.
    #[must_use]
    pub fn writes(&self) -> &[(u16, u16)] {
        &self.written
    }

    /// Simulate an external vote. Clocks must be up before either the
    /// mux or the combo isolation gate is opened.
    pub fn resource(&mut self, r: Resource, on: bool) -> bool {
        if self.fault == Some(Fault::Refuse(r, on)) {
            self.clear();
            return false;
        }
        let bit = 1 << r as u8;
        if (self.votes & bit != 0) == on
            || (on
                && match r {
                    Resource::Repeater => self.votes != 0,
                    Resource::Utmi => self.votes & 1 == 0,
                    Resource::Clocks => self.votes & 2 == 0,
                    Resource::ClockMux | Resource::Pipe => self.votes & 4 == 0,
                })
        {
            self.bad += 1;
            return false;
        }
        self.votes ^= bit;
        self.resources.push((r, on));
        true
    }
    /// Raise a dedicated wake signal while assistance is enabled.
    pub fn wake(&mut self, line: Line) {
        match line {
            Line::Wake | Line::Connection if self.regs[ASSIST] & 1 != 0 => {
                self.hs_irq |= if line == Line::Connection { 16 } else { 1 };
                if line == Line::Connection {
                    self.regs[EVENTS] |= 1 << 16;
                }
            }
            Line::SuperSpeed if self.regs[U3] & 1 != 0 => self.regs[U3] |= 1 << 28,
            _ => {}
        }
    }
    fn accessible(&mut self, offset: usize) -> bool {
        if self.votes & 7 != 7
            || offset >= COMBO && self.votes & 16 == 0
            || self.link_pulse.is_some() && offset != BLK + b::LINK_CLKRST.offset
        {
            self.bad += 1;
            return false;
        }
        true
    }

    fn reset(&mut self, now: Instant, value: u32, old: u32) {
        if value & 1 != 0 {
            self.regs[SRAM] &= 3;
            self.sram = None;
            self.rx = None;
            self.pending = None;
            self.regs[CR] &= !16;
            self.regs[TX] = 0;
            self.switch = None;
        } else if old & 1 != 0 {
            if self.regs[index(COMBO, c::PHY_CONFIG0)] & 2 == 0
                || self.regs[index(COMBO, c::PHY_CONFIG2)] & (1 << 24) != 0
            {
                self.bad += 1;
            }
            self.rx = Some(now + self.cfg.calibration);
            if self.fault != Some(Fault::Sram) {
                self.sram = Some(self.cfg.sram);
            }
        }
    }
    fn rising(&mut self, now: Instant) {
        if let Some(left) = self.sram {
            if left <= 1 {
                self.sram = None;
                self.regs[SRAM] |= 4;
            } else {
                self.sram = Some(left - 1);
            }
        }
        let cmd = self.regs[CR];
        let addr = (cmd >> 16) as u16;
        self.regs[CR] &= !16;
        if self.fault == Some(Fault::Idle) {
            self.regs[CR] |= 16;
        }
        if self.regs[WR] & 1 != 0 {
            self.pending = Some((addr, Some((self.regs[WR] >> 16) as u16)));
        } else if self.regs[RD] & 1 != 0 {
            self.pending = Some((addr, None));
        } else if let Some((addr, value)) = self.pending.take() {
            if self.fault == Some(Fault::NoAck(addr)) {
                return;
            }
            self.regs[CR] |= 16;
            if let Some(v) = value {
                self.cr.insert(addr, v);
                self.written.push((addr, v));
            } else {
                let v = if matches!(addr, 0x313e | 0x323e) {
                    u16::from(
                        self.rx.is_some_and(|at| now >= at)
                            && self.fault != Some(Fault::Calibration),
                    ) << 1
                } else {
                    self.cr(addr)
                };
                self.regs[RD] = u32::from(v) << 16;
            }
        }
    }

    fn update_switch(&mut self, now: Instant) {
        if self.switch.is_none_or(|at| now < at) || self.fault == Some(Fault::Crossbar) {
            return;
        }
        self.switch = None;
        self.regs[TCPC] &= !16;
        if self.fault == Some(Fault::Timeout) {
            self.regs[T_STS] |= 2;
        } else {
            self.regs[T_STS] |= 1;
            let flip = self.regs[index(COMBO, c::TCA_CONFIG)] & 4;
            self.regs[index(TCA, t::GEN_STATUS)] = (self.regs[TCPC] & 3) | flip | (flip << 2);
        }
    }
    fn retention(&mut self, value: u32) {
        if value & 1 == 0 {
            self.regs[EVENTS] = 0;
            self.hs_irq = 0;
            return;
        }
        self.regs[HANDOFF] &= !0x11;
        self.regs[EVENTS] = match self.fault {
            Some(Fault::Active) => 1 << 18,
            Some(Fault::Disconnect) => 1 << 16,
            Some(Fault::Retain) => 0,
            _ => 1,
        };
    }
    fn handoff(&mut self, value: u32) {
        if self.regs[ASSIST] & 1 == 0 {
            return;
        }
        if value & (1 << 16) != 0 && self.fault != Some(Fault::Restore) {
            self.hs_irq = 0;
            self.regs[EVENTS] |= 2;
        }
        if value & (1 << 20) != 0 && self.fault != Some(Fault::Bypass) {
            self.regs[EVENTS] |= 4;
            if self.fault != Some(Fault::Done) {
                self.regs[HANDOFF] |= 1;
            }
            if self.fault == Some(Fault::WakeError) {
                self.regs[HANDOFF] |= 16;
            }
        }
    }
    fn eusb(&mut self, now: Instant, i: usize, old: u32, value: u32) {
        let elapsed = |at: Option<Instant>, d| at.is_some_and(|t| now.since(t) >= d);
        if i == index(BLK, b::LINK_CLKRST) {
            if value & 1 != 0 {
                self.link_pulse = Some(now);
            } else if old & 1 != 0 {
                if !elapsed(self.link_pulse, us(10)) {
                    self.bad += 1;
                }
                self.link_pulse = None;
            }
        } else if i == index(EUSB, e::TESTSE) && value & 64 == 0 {
            self.iddq = Some(now);
        } else if i == index(EUSB, e::RST_CTRL) {
            if value & 1 == 0 && old & 1 != 0 {
                if !elapsed(self.iddq, us(10)) {
                    self.bad += 1;
                }
                self.rext = Some(now);
            }
            if value & 16 == 0 && old & 16 != 0 && !elapsed(self.enabled, us(3528)) {
                self.bad += 1;
            }
        } else if i == index(EUSB, e::CMN_CTRL) && old & 1 == 0 && value & 1 != 0 {
            if !elapsed(self.rext, us(10)) {
                self.bad += 1;
            }
            self.enabled = Some(now);
        } else if i == index(EUSB, e::CMN_CTRL)
            && old & 1 != 0
            && value & 1 == 0
            && self.enabled.is_some()
        {
            if !elapsed(self.enabled, us(3528)) {
                self.bad += 1;
            }
            self.enabled = None;
        }
    }
}

impl DwordRegs for PhyModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        let i = offset / 4;
        if i == T_STS {
            self.update_switch(cx.now());
        }
        if i == TX {
            if self.regs[TX] & 0xf000 != 0 {
                if self.fault != Some(Fault::TxRequest) {
                    self.regs[TX] &= !0xf000;
                }
            } else if self.fault != Some(Fault::TxAck) {
                self.regs[TX] &= !0xf_0000;
            }
        }
        self.regs[i]
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let i = offset / 4;
        if self.fault == Some(Fault::Ignore(offset)) {
            return;
        }
        let old = self.regs[i];
        self.regs[i] = value;
        let now = cx.now();
        match i {
            CR => {
                self.regs[i] = (value & !16) | (old & 16);
                if old & 256 == 0 && value & 256 != 0 {
                    self.rising(now);
                }
            }
            SRAM => {
                self.regs[i] = (value & 3) | (old & 4);
                if old & 2 == 0 && value & 2 != 0 {
                    self.regs[i] &= !4;
                    if self.fault != Some(Fault::Patch) {
                        self.sram = Some(self.cfg.patch);
                    }
                }
            }
            TX => {
                self.regs[i] = (value & 0xffff) | ((value & 0xf000) << 4);
            }
            T_STS => self.regs[i] = old & !value,
            TCPC if value & 16 != 0 => self.switch = Some(now + self.cfg.crossbar),
            ASSIST => self.retention(value),
            HANDOFF => self.handoff(value),
            U3 if value & 1 == 0 => self.regs[i] &= !(1 << 28),
            _ if i == index(COMBO, c::PHY_RST_CTRL) => self.reset(now, value, old),
            _ if offset < COMBO => self.eusb(now, i, old, value),
            _ => {}
        }
    }
}
impl Device for PhyModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, width) {
            return v;
        }
        if !self.accessible(off) {
            return width.mask();
        }
        self.read_dwords(cx, off, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, value: u64) {
        if self.presence.accepts(off, width) && self.accessible(off) {
            self.write_dwords(cx, off, width, value);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.votes & 4 != 0
            && (self.hs_irq & !self.regs[MASKS] != 0 || self.regs[U3] & (1 << 28) != 0)
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.irq_asserted() {
            return vec![];
        }
        let hs = self.hs_irq & !self.regs[MASKS];
        let mut lines = Vec::new();
        if hs & 1 != 0 {
            lines.push(vector(Line::Wake));
        }
        if hs & 16 != 0 {
            lines.push(vector(Line::Connection));
        }
        if self.regs[U3] & (1 << 28) != 0 {
            lines.push(vector(Line::SuperSpeed));
        }
        lines
    }
}
