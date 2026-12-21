//! Two PM8008 addresses with seven independently faultable LDOs.
#![forbid(unsafe_code)]
use hw::Kind;
use i2c::Addr;
use pm8008::{
    Rail,
    regs::{
        ENABLE_BIT, LDO_ENABLE, LDO_MODE_CTL1, LDO_MODE_LPM, LDO_MODE_NPM,
        LDO_OCP_BROADCAST_EN_BIT, LDO_OCP_CTL1, LDO_STATUS1, LDO_STEPPER_CTL, MISC_CHIP_ENABLE,
        MISC_PAGE, MODE_PRIMARY_MASK, MODE_STATE_BYPASS, MODE_STATE_LPM, MODE_STATE_NPM,
        PM8008_SUBTYPE, REVID_PAGE, VREG_OCP_BIT, VREG_OCP_STATUS_CLR, VREG_READY_BIT,
    },
};
use qcom_i2c_pmic::Config as Routing;
use qcom_i2c_pmic_model::{ModelConfig as PmicConfig, Pmic};
use sim::Presence;
use spmi::{Data, Peripheral};
use spmi_model::{Page, Ram, Target, TargetBus};

/// Simulated bus addresses. Logical ID zero is MISC.
pub const ROUTING: Routing<2> = Routing {
    addresses: [Addr::new(0x2a), Addr::new(0x2b)],
};
/// Firmware state used to populate both targets.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// Handoff CHIP_ENABLE.
    pub chip_enabled: bool,
    /// Firmware-enabled LDO mask.
    pub enabled: u8,
    /// STEPPER_CTL bytes in output order.
    pub stepper: [u8; 7],
    /// Number of status reads before a newly enabled output is ready.
    pub ready_after: u8,
}
/// Faults local to one output.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Hold the output below target.
    Stuck(bool),
    /// Set the current fault latch.
    OverCurrent,
    /// Accept but ignore the next VSET high byte.
    LostHigh,
    /// Acknowledge but drop the next write to this register.
    Discard(u8),
    /// NAK the next VSET high byte.
    NakHigh,
}
/// One regulator page.
pub struct Output {
    cfg: ModelConfig,
    presence: Presence,
    bytes: [u8; 256],
    count: u8,
    stuck: bool,
    current: bool,
    discard: Option<u8>,
    nak: bool,
}
impl Output {
    /// Build one LDO at the minimum voltage and in normal mode.
    pub fn new(rail: Rail, cfg: ModelConfig) -> Self {
        let mut bytes = [0; 256];
        let mv: u16 = if matches!(rail, Rail::L1 | Rail::L2) {
            528
        } else {
            1504
        };
        bytes[0x40..0x42].copy_from_slice(&mv.to_le_bytes());
        bytes[usize::from(LDO_STEPPER_CTL)] = cfg.stepper[rail as usize];
        bytes[usize::from(LDO_MODE_CTL1)] = 0xa7;
        bytes[usize::from(LDO_ENABLE)] = if cfg.enabled & rail.bit() != 0 {
            0xc0
        } else {
            0x40
        };
        Self {
            bytes,
            cfg,
            presence: Presence::new(256),
            count: 0,
            current: false,
            stuck: false,
            discard: None,
            nak: false,
        }
    }
    /// Original settings.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove this peripheral.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject one output fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stuck(v) => self.stuck = v,
            Fault::OverCurrent => self.current = true,
            Fault::LostHigh => self.discard = Some(0x41),
            Fault::Discard(offset) => self.discard = Some(offset),
            Fault::NakHigh => self.nak = true,
        }
    }
    /// Raw stored register value.
    pub fn byte(&self, reg: u8) -> u8 {
        self.bytes[usize::from(reg)]
    }
    fn status(&mut self) -> u8 {
        let mut value = if self.current { VREG_OCP_BIT } else { 0 };
        if self.byte(LDO_ENABLE) & ENABLE_BIT != 0 {
            if self.count == 0 && !self.stuck && !self.current {
                value |= VREG_READY_BIT;
            }
            self.count = self.count.saturating_sub(1);
            value |= match self.byte(LDO_MODE_CTL1) & MODE_PRIMARY_MASK {
                LDO_MODE_NPM => MODE_STATE_NPM,
                LDO_MODE_LPM => MODE_STATE_LPM,
                _ => MODE_STATE_BYPASS,
            };
        }
        value
    }
    fn set(&mut self, reg: u8, v: u8) -> Result<(), Kind> {
        if self.discard == Some(reg) {
            self.discard = None;
            return Ok(());
        }
        match reg {
            LDO_OCP_CTL1 if v & VREG_OCP_STATUS_CLR != 0 => self.current = false,
            LDO_ENABLE if v & ENABLE_BIT != 0 && self.byte(reg) & ENABLE_BIT == 0 => {
                self.count = self.cfg.ready_after;
            }
            0x41 if core::mem::take(&mut self.nak) => return Err(Kind::Device),
            _ => {}
        }
        self.bytes[usize::from(reg)] = v;
        Ok(())
    }
}
impl Target for Output {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        match data {
            Data::Write(bytes) => {
                for (i, &v) in bytes.iter().enumerate() {
                    self.set(offset + i as u8, v)?;
                }
            }
            Data::Read(bytes) => {
                for (i, v) in bytes.iter_mut().enumerate() {
                    let r = offset + i as u8;
                    *v = if r == LDO_STATUS1 {
                        self.status()
                    } else {
                        self.byte(r)
                    };
                }
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        u8::from(self.current && self.byte(LDO_OCP_CTL1) & LDO_OCP_BROADCAST_EN_BIT != 0)
    }
}
/// Connect both I²C targets to a bus.
pub fn bus(cfg: ModelConfig) -> i2c_model::TargetBus {
    let mut id = Ram::default();
    id.0[..6].copy_from_slice(&[0, 0, 1, 2, 0x51, PM8008_SUBTYPE]);
    let mut misc = Page::default();
    misc[MISC_CHIP_ENABLE] = 0xc0 | u8::from(cfg.chip_enabled);
    let chip = TargetBus::default()
        .with(Peripheral::new(0, REVID_PAGE).unwrap(), id)
        .with(Peripheral::new(0, MISC_PAGE).unwrap(), misc);
    let mut outputs = TargetBus::default();
    for rail in Rail::ALL {
        outputs.attach(
            Peripheral::new(1, rail.page()).unwrap(),
            Output::new(rail, cfg),
        );
    }
    i2c_model::TargetBus::new()
        .with(ROUTING.addresses[0], Pmic::new(PmicConfig::default(), chip))
        .with(
            ROUTING.addresses[1],
            Pmic::new(PmicConfig { sid: 1, pages: &[] }, outputs),
        )
}
/// Inspect or stimulate an output in a fixture.
pub fn output(bus: &mut i2c_model::TargetBus, rail: Rail) -> &mut Output {
    bus.target_mut::<Pmic>(ROUTING.addresses[1])
        .unwrap()
        .bus
        .target(Peripheral::new(1, rail.page()).unwrap())
        .unwrap()
}
/// Master control page, including the chip vote and shutdown policy.
pub fn misc(bus: &mut i2c_model::TargetBus) -> &mut Page {
    bus.target_mut::<Pmic>(ROUTING.addresses[0])
        .unwrap()
        .bus
        .target(Peripheral::new(0, MISC_PAGE).unwrap())
        .unwrap()
}
/// Architectural chip enable including firmware and LDO votes.
pub fn chip_enabled(bus: &mut i2c_model::TargetBus) -> bool {
    let status = misc(bus)[MISC_CHIP_ENABLE];
    assert_eq!(status & 0xfe, 0xc0);
    status & 1 != 0
}
