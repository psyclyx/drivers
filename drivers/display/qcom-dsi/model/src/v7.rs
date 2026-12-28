//! Lanes and 3 nm PLL of the v7.2 D-PHY.
use super::{PhyFault, PhyModelConfig};
use hw::Reg;
use qcom_dsi::v7::{
    PLL_OFFSET,
    regs::{
        CLK_CFG0, CTRL_0, CTRL_1, CTRL_4, GLBL_DIGTOP_SPARE4, GLBL_DIGTOP_SPARE10, LANE_CTRL1,
        LANE_CTRL2, LANE_CTRL3, LANE_STATUS0, LANE_STATUS1, PHY_STATUS, PLL_CNTRL,
        PLL_COMMON_STATUS_ONE, PLL_CORE_INPUT_OVERRIDE, PLL_DECIMAL_DIV_START_1,
        PLL_PLL_RST_CONTROLS,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Lane block with the PLL window at [`PLL_OFFSET`].
pub struct PhyV7Model {
    cfg: PhyModelConfig,
    presence: Presence,
    words: [u32; 512],
    ready: bool,
    unlocked: bool,
    stuck: bool,
    miss: u8,
    ignore_divider: bool,
    ignore_stop: bool,
    /// Resets of the analog part and the PLL since the last power-up.
    resets: [bool; 2],
    clamped: bool,
    early: bool,
}
impl Default for PhyV7Model {
    fn default() -> Self {
        Self::new(PhyModelConfig::default())
    }
}
impl PhyV7Model {
    /// A PHY in its power-on state.
    #[must_use]
    pub fn new(cfg: PhyModelConfig) -> Self {
        let mut words = [0; 512];
        words[LANE_STATUS0.offset / 4] = u32::from(cfg.ulps);
        words[LANE_STATUS1.offset / 4] = u32::from(cfg.stop);
        Self {
            cfg,
            presence: Presence::new(2048),
            words,
            ready: cfg.ready,
            unlocked: false,
            stuck: false,
            miss: 0,
            ignore_divider: false,
            ignore_stop: false,
            resets: [false; 2],
            clamped: false,
            early: false,
        }
    }
    /// Original settings.
    #[must_use]
    pub const fn config(&self) -> &PhyModelConfig {
        &self.cfg
    }
    /// Inject or release a fault.
    pub fn inject(&mut self, fault: PhyFault) {
        match fault {
            PhyFault::Unlock => self.unlocked = true,
            PhyFault::Stuck => self.stuck = true,
            PhyFault::Reference(on) => self.ready = on,
            PhyFault::IgnoreDivider => self.ignore_divider = true,
            PhyFault::MissReset(n) => self.miss = n,
            PhyFault::IgnoreStop => self.ignore_stop = true,
            PhyFault::Recover => {
                self.unlocked = false;
                self.stuck = false;
                self.miss = 0;
                self.ignore_divider = false;
                self.ignore_stop = false;
            }
        }
    }
    /// Remove both windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inspect the lane region.
    #[must_use]
    pub fn get(&self, r: Reg<u32>) -> u32 {
        self.words[r.offset / 4]
    }
    /// Inspect the PLL region.
    #[must_use]
    pub fn pll(&self, r: Reg<u32>) -> u32 {
        self.words[(PLL_OFFSET + r.offset) / 4]
    }
    /// Whether the clamps hold the pads.
    #[must_use]
    pub const fn clamped(&self) -> bool {
        self.clamped
    }
    /// A wake request went out before the lanes were in ULPS again.
    #[must_use]
    pub const fn early(&self) -> bool {
        self.early
    }
    /// A power cycle of the display domain. Refuse it unless the pads are
    /// clamped in ULPS, the reference has no vote and the PLL is off.
    #[must_use]
    pub fn collapse(&mut self) -> bool {
        let lanes = self.get(LANE_CTRL1) & 31;
        if lanes == 0
            || !self.clamped
            || self.get(LANE_STATUS0) & lanes != 0
            || self.get(GLBL_DIGTOP_SPARE10) & 1 != 0
            || self.get(PLL_CNTRL) & 1 != 0
        {
            return false;
        }
        *self = Self {
            clamped: true,
            ..Self::new(self.cfg)
        };
        true
    }
}
impl DwordRegs for PhyV7Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == PHY_STATUS.offset {
            // Without a vote there is no reference.
            return u32::from(self.ready) & self.get(GLBL_DIGTOP_SPARE10);
        }
        self.words[o / 4]
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.ignore_divider && o == CLK_CFG0.offset
            || self.ignore_stop && o == PLL_CNTRL.offset && v == 0
            || o == LANE_STATUS0.offset
            || o == LANE_STATUS1.offset
            || o == PLL_OFFSET + PLL_COMMON_STATUS_ONE.offset
        {
            return;
        }
        // The PLL loses its settings without bias, and takes no others.
        if o >= PLL_OFFSET && self.get(CTRL_0) & 32 == 0 {
            return;
        }
        self.words[o / 4] = v;
        if o == CTRL_0.offset && v & 32 == 0 {
            self.words[PLL_OFFSET / 4..].fill(0);
        }
        if o == GLBL_DIGTOP_SPARE4.offset && v == 1 {
            self.resets[0] = true;
        }
        if o == CTRL_1.offset && v & 0x80 != 0 {
            self.resets[1] = true;
        }
        if o == CTRL_4.offset {
            self.clamped = v & 1 != 0;
        }
        if o == LANE_CTRL3.offset && v != 0 && self.miss != 0 {
            self.miss -= 1;
            return;
        }
        if o == PLL_CNTRL.offset {
            let lock = v & 1 != 0
                && !self.unlocked
                && self.resets == [true; 2]
                && self.pll(PLL_PLL_RST_CONTROLS) == 0xff
                && self.pll(PLL_CORE_INPUT_OVERRIDE) == 0x12
                && self.pll(PLL_DECIMAL_DIV_START_1) > 0
                && self.get(CTRL_0) & 32 != 0;
            self.words[(PLL_OFFSET + PLL_COMMON_STATUS_ONE.offset) / 4] = u32::from(lock);
        }
        if self.stuck {
            return;
        }
        if o == LANE_CTRL1.offset {
            self.words[LANE_STATUS0.offset / 4] &= !v;
            self.words[LANE_STATUS1.offset / 4] &= !v;
        }
        if o == LANE_CTRL2.offset || o == LANE_CTRL3.offset {
            self.early |= o == LANE_CTRL2.offset && v & self.get(LANE_STATUS0) != 0;
            self.words[LANE_STATUS0.offset / 4] |= v;
            self.words[LANE_STATUS1.offset / 4] |= v;
        }
    }
}
impl Device for PhyV7Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}

/// Lane block in the address space of [`Link`].
pub const PHY: usize = 0x1000;
/// Display clock MISC word in the address space of [`Link`].
pub const MISC: usize = 0x2000;

/// A host, its PHY and the shared clock word in one address space.
pub struct Link {
    /// Host and its peripheral bus.
    pub host: super::Host,
    /// Lanes and PLL.
    pub phy: PhyV7Model,
    misc: u32,
    presence: Presence,
}
impl Link {
    /// Connect targets to a v2.10 host.
    #[must_use]
    pub fn new(bus: dsi_model::TargetBus) -> Self {
        Self {
            host: super::Host::with_config(
                bus,
                super::ModelConfig {
                    version: 0x200a_0000,
                    ..super::ModelConfig::default()
                },
            ),
            phy: PhyV7Model::default(),
            misc: 0,
            presence: Presence::new(MISC + 4),
        }
    }
    /// Remove all windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// A power cycle of the display domain, if the PHY stands it and its
    /// reset is masked.
    #[must_use]
    pub fn collapse(&mut self) -> bool {
        if self.misc & 1 == 0 || !self.phy.collapse() {
            return false;
        }
        self.host.collapse();
        true
    }
}
impl DwordRegs for Link {
    fn read_dword(&mut self, c: &mut Ctx, o: usize) -> u32 {
        match o {
            0..0x400 => self.host.read_dword(c, o),
            PHY..0x1800 => self.phy.read_dword(c, o - PHY),
            MISC => self.misc,
            _ => u32::MAX,
        }
    }
    fn write_dword(&mut self, c: &mut Ctx, o: usize, v: u32) {
        match o {
            0..0x400 => self.host.write_dword(c, o, v),
            PHY..0x1800 => self.phy.write_dword(c, o - PHY, v),
            MISC => self.misc = v,
            _ => (),
        }
    }
}
impl Device for Link {
    fn mmio_read(&mut self, c: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(c, o, w))
    }
    fn mmio_write(&mut self, c: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(c, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.host.irq_asserted()
    }
}
