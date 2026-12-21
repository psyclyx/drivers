//! Combined host, D-PHY, PLL and display clock gates for retention tests.
//! Offsets in this fixture are synthetic. The host starts at zero.
use super::{Host, PhyModel, PhyModelConfig};
use dsi_model::TargetBus;
use qcom_dsi::{
    power::Index,
    regs::{
        CTRL, CTRL0, FIFO_STATUS, HW_VERSION, LANE_CTRL, LANE_CTRL1, LANE_CTRL2, LANE_STATUS0,
        LANE_STATUS1, LN_DCTRL, PLL_CNTRL, VERSION,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Lane block in the synthetic address space.
pub const PHY: usize = 0x1000;
/// Display clock MISC word in the synthetic address space.
pub const MISC: usize = 0x2000;

/// Initial windows and link selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Initial host state.
    pub host: super::ModelConfig,
    /// Reference and lane states.
    pub phy: PhyModelConfig,
    /// Reset and gate controls, including the other link's fields.
    pub misc: u32,
    /// Link served by this host.
    pub index: Index,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            host: super::ModelConfig::default(),
            phy: PhyModelConfig::default(),
            misc: 0,
            index: Index::Dsi0,
        }
    }
}

/// Retention-specific fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore writes to one offset across all windows.
    Ignore(usize),
    /// Restore writes.
    Recover,
}
/// One host and PLL with shared register and explicit FreezeIO enforcement.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    /// Host and its peripheral bus.
    pub host: Host,
    /// Independent PLL and lane controls.
    pub phy: PhyModel,
    misc: u32,
    ignore: Option<usize>,
    frozen: bool,
    pulse: bool,
    early: bool,
}

impl Model {
    /// Bind a peripheral bus and initial register state.
    #[must_use]
    pub fn new(bus: TargetBus, cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(MISC + 4),
            host: Host::with_config(bus, cfg.host),
            phy: PhyModel::new(cfg.phy),
            misc: cfg.misc,
            ignore: None,
            frozen: false,
            pulse: false,
            early: false,
        }
    }
    /// Original register settings.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Ignore or restore a posted write.
    pub fn inject(&mut self, fault: Fault) {
        self.ignore = match fault {
            Fault::Ignore(offset) => Some(offset),
            Fault::Recover => None,
        };
    }
    /// Remove all four register regions.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Shared MISC word.
    #[must_use]
    pub const fn misc(&self) -> u32 {
        self.misc
    }
    /// Pads still clamped after collapse.
    #[must_use]
    pub const fn frozen(&self) -> bool {
        self.frozen
    }
    /// A wake signal or release edge preceded its required setup.
    #[must_use]
    pub const fn early(&self) -> bool {
        self.early
    }
    fn controls(&self) -> u32 {
        self.misc >> (self.cfg.index as u32)
    }

    /// Model a completed display domain power cycle while the pads are
    /// frozen. The panel and MISC word survive. Reject unsafe entry.
    #[must_use]
    pub fn collapse(&mut self) -> bool {
        let lanes = self.phy.get(LANE_CTRL1) & 31;
        if self.frozen
            || lanes == 0
            || self.phy.get(LANE_STATUS0) & lanes != 0
            || self.controls() & 0x2a1 != 1
            || self.phy.get(PLL_CNTRL) & 1 != 0
            || self.phy.get(CTRL0) & 0x7f != 0
            || self.host.get(CTRL) & 2 != 0
            || self.host.get(LANE_CTRL) & (1 << 28) != 0
        {
            return false;
        }
        self.frozen = true;
        self.host.words.fill(0);
        self.host.set(VERSION, self.cfg.host.version);
        self.host.set(HW_VERSION, self.cfg.host.hardware);
        self.host.set(FIFO_STATUS, self.cfg.host.fifo);
        self.host.fifo.clear();
        self.host.flush = false;
        self.host.running_total = 0;
        self.host.running_vertical = 0;
        self.phy = PhyModel::new(self.cfg.phy);
        // No StopState indication is available behind the clamps.
        self.phy.words[LANE_STATUS1.offset / 4] = 0;
        true
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, c: &mut Ctx, o: usize) -> u32 {
        match o {
            0..0x400 => self.host.read_dword(c, o),
            PHY..0x1800 => self.phy.read_dword(c, o - PHY),
            MISC => self.misc,
            _ => u32::MAX,
        }
    }
    fn write_dword(&mut self, c: &mut Ctx, o: usize, v: u32) {
        if self.ignore == Some(o) {
            return;
        }
        match o {
            0..0x400 => self.host.write_dword(c, o, v),
            PHY..0x1800 => {
                let offset = o - PHY;
                if self.frozen {
                    if offset == LN_DCTRL.at(3, 0x80).offset {
                        if v & 1 != 0 {
                            let lanes = self.phy.get(LANE_CTRL1) & 31;
                            self.pulse = lanes != 0
                                && self.phy.get(LANE_STATUS0) & lanes == 0
                                && self.controls() & 1 == 0;
                            self.early |= !self.pulse;
                        } else if self.pulse {
                            self.frozen = false;
                            self.pulse = false;
                        }
                    }
                    if (offset == LANE_CTRL2.offset || offset == PLL_CNTRL.offset) && v != 0 {
                        self.early = true;
                    }
                }
                self.phy.write_dword(c, offset, v);
            }
            MISC => self.misc = v,
            _ => (),
        }
    }
}
impl Device for Model {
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
