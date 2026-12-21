//! PM6150L charge-pump and comparator model.
//! Soft start is represented by live-status probes. The adapter supplies
//! bus time. Bias selectors and boost headroom are checked on each write.
#![forbid(unsafe_code)]
use hw::Kind;
use qcom_lcdb::{
    Config, Timings, Voltages,
    regs::{
        HWEN_RDY_BIT, INT_RT_STATUS, LCDB_BST_OUTPUT_VOLTAGE, LCDB_BST_SS_CTL,
        LCDB_BST_VREG_OK_CTL, LCDB_ENABLE_CTL1, LCDB_LDO_FORCE_PD_CTL, LCDB_LDO_OUTPUT_VOLTAGE,
        LCDB_LDO_SOFT_START_CTL, LCDB_LDO_VREG_OK_CTL, LCDB_MODULE_RDY, LCDB_NCP_OUTPUT_VOLTAGE,
        LCDB_NCP_SOFT_START_CTL, LCDB_NCP_VREG_OK_CTL, LCDB_REVISION3, LCDB_REVISION4, LCDB_STS1,
        LDO_FORCE_PD_EN_BIT, LDO_FORCE_PD_MODE, LDO_VREG_OK_BIT, MODULE_EN_BIT, MODULE_RDY_BIT,
        NCP_VREG_OK_BIT, SC_ERROR_RT_STS_BIT, VREG_OK_RT_STS_BIT,
    },
};
use spmi::{Data, Peripheral};
use spmi_model::{Ram, Target, TargetBus};
/// Synthetic peripheral for tests.
pub const PAGE: Peripheral = Peripheral::new(2, 0x67).unwrap();
/// PMIC arbiter channels.
pub const PAGES: [Peripheral; 1] = [PAGE];
/// Driver configuration for the synthetic page.
pub const CONFIG: Config = Config::pm6150l(PAGE);
/// Boot registers and analog comparator behavior.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Initial module control.
    pub control: u8,
    /// BST, LDO and NCP raw voltage selectors.
    pub selectors: [u8; 3],
    /// Firmware timing registers.
    pub timings: Timings,
    /// Number of startup polls that read low. None means stuck low.
    pub startup: Option<u8>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            control: 0,
            selectors: [40, 21, 21],
            timings: Timings {
                soft: [2, 1, 3],
                debounce: [1, 2, 3],
            },
            startup: Some(1),
        }
    }
}
/// Per-instance injected behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore one write to this offset.
    Ignore(u8),
    /// Confirmed short that clears on discharge.
    Short,
    /// Live short until externally removed.
    Stuck(bool),
    /// High for one IRQ read.
    Transient,
}
/// One PMIC peripheral.
pub struct Model {
    cfg: ModelConfig,
    regs: Ram,
    startup: Option<u8>,
    ignore: Option<u8>,
    short: bool,
    stuck: bool,
    transient: bool,
    presence: sim::Presence,
    /// Count switch-offs without the force-discharge workaround.
    pub unforced: usize,
    /// Count live writes with less than 150 mV headroom.
    pub low_boost: usize,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Set initial register contents.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = Ram::default();
        regs.0[LCDB_REVISION3 as usize] = 2;
        regs.0[LCDB_REVISION4 as usize] = 1;
        regs.0[LCDB_ENABLE_CTL1 as usize] = cfg.control;
        if cfg.control & MODULE_EN_BIT != 0 {
            regs.0[LCDB_MODULE_RDY as usize] = MODULE_RDY_BIT;
        }
        for (r, v) in [
            LCDB_BST_OUTPUT_VOLTAGE,
            LCDB_LDO_OUTPUT_VOLTAGE,
            LCDB_NCP_OUTPUT_VOLTAGE,
        ]
        .into_iter()
        .zip(cfg.selectors)
        .chain(
            [
                LCDB_BST_SS_CTL,
                LCDB_LDO_SOFT_START_CTL,
                LCDB_NCP_SOFT_START_CTL,
            ]
            .into_iter()
            .zip(cfg.timings.soft),
        )
        .chain(
            [
                LCDB_BST_VREG_OK_CTL,
                LCDB_LDO_VREG_OK_CTL,
                LCDB_NCP_VREG_OK_CTL,
            ]
            .into_iter()
            .zip(cfg.timings.debounce),
        ) {
            regs.0[r as usize] = v;
        }
        let mut m = Self {
            cfg,
            regs,
            startup: Some(0),
            ignore: None,
            short: false,
            stuck: false,
            transient: false,
            presence: sim::Presence::new(256),
            unforced: 0,
            low_boost: 0,
        };
        m.refresh();
        m
    }
    /// Initial conditions.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Current register.
    pub fn reg(&self, r: u8) -> u8 {
        self.regs.0[usize::from(r)]
    }
    /// Physical output levels.
    pub fn voltages(&self) -> Voltages {
        Voltages::decode(
            self.reg(LCDB_BST_OUTPUT_VOLTAGE),
            self.reg(LCDB_LDO_OUTPUT_VOLTAGE),
            self.reg(LCDB_NCP_OUTPUT_VOLTAGE),
        )
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Ignore(off) => self.ignore = Some(off),
            Injection::Short => self.short = true,
            Injection::Transient => self.transient = true,
            Injection::Stuck(v) => self.stuck = v,
        }
        self.refresh();
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn refresh(&mut self) {
        let short = self.short || self.stuck || self.transient;
        let ok = self.reg(LCDB_MODULE_RDY) & MODULE_RDY_BIT != 0
            && self.reg(LCDB_ENABLE_CTL1) & MODULE_EN_BIT != 0
            && self.startup == Some(0)
            && !short;
        self.regs.0[INT_RT_STATUS as usize] = if short {
            SC_ERROR_RT_STS_BIT
        } else if ok {
            VREG_OK_RT_STS_BIT
        } else {
            0
        };
        self.regs.0[LCDB_STS1 as usize + 2] = if ok { LDO_VREG_OK_BIT } else { 0 };
        self.regs.0[LCDB_STS1 as usize + 3] = if ok { NCP_VREG_OK_BIT } else { 0 };
    }
}
impl Target for Model {
    fn pending(&self) -> u8 {
        if self.presence.is_present() {
            self.reg(INT_RT_STATUS)
        } else {
            0
        }
    }
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        let write = matches!(data, Data::Write(_));
        if write && self.ignore == Some(offset) {
            self.ignore = None;
            return Ok(());
        }
        let was = self.reg(LCDB_ENABLE_CTL1);
        self.regs.transfer(offset, data)?;
        if write {
            let ctl = self.reg(LCDB_ENABLE_CTL1);
            if ctl & MODULE_EN_BIT != 0 {
                if was & MODULE_EN_BIT == 0 {
                    self.startup = self.cfg.startup;
                }
                let v = self.voltages();
                self.low_boost += usize::from(v.boost < v.outputs.ldo.max(v.outputs.ncp) + 150_000);
            } else if ctl & HWEN_RDY_BIT == 0 && was & (MODULE_EN_BIT | HWEN_RDY_BIT) != 0 {
                let force = LDO_FORCE_PD_MODE | LDO_FORCE_PD_EN_BIT;
                self.unforced += usize::from(
                    was & MODULE_EN_BIT != 0 && self.reg(LCDB_LDO_FORCE_PD_CTL) & force != force,
                );
                self.short = false;
            }
        } else if offset == INT_RT_STATUS {
            self.transient = false;
            self.startup = self.startup.map(|n| n.saturating_sub(1));
        }
        self.refresh();
        Ok(())
    }
}
/// Create a single-page simulation.
pub fn bus() -> TargetBus {
    TargetBus::default().with(PAGE, Model::default())
}
