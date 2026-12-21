//! TRI-LED and optional PBS power sequence targets.
#![forbid(unsafe_code)]
use hw::Kind;
use qcom_tri_led::{
    Config, Source,
    regs::{
        PBS_ARG, PBS_DISABLE, PBS_ENABLE, PBS_TRIG_CLR, PBS_TRIG_SET, TRILED_REG_EN_CTL,
        TRILED_SUBTYPE_LED2H0L12, TRILED_SUBTYPE_LED3H0L12, TRILED_TYPE,
    },
};
use spmi::{Data, Peripheral};
use spmi_model::{Injection, Page, Target, TargetBus};
/// LED block address in the synthetic bus.
pub const LED: Peripheral = Peripheral::new(1, 0xcd).unwrap();
/// Optional programmable sequence page.
pub const PBS: Peripheral = Peripheral::new(1, 0x5b).unwrap();
/// Three cross-wired outputs.
pub const CONFIG: Config = Config {
    page: LED,
    sources: [
        Some(Source::new(1)),
        Some(Source::new(0)),
        Some(Source::new(2)),
    ],
    pbs: None,
};
/// Two outputs with a shared boost vote.
pub const DUAL: Config = Config {
    page: LED,
    sources: [Some(Source::new(1)), Some(Source::new(0)), None],
    pbs: Some(PBS),
};
/// Peripheral selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelConfig {
    /// Current sink with firmware enable bits.
    Led {
        /// Chip subtype.
        subtype: u8,
        /// Initial enable register.
        control: u8,
    },
    /// PBS mailbox.
    Pbs,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::Led {
            subtype: TRILED_SUBTYPE_LED3H0L12,
            control: 0x12,
        }
    }
}
/// One SPMI page.
pub struct Model {
    cfg: ModelConfig,
    page: Page,
    armed: bool,
    /// Completed PBS transactions in order.
    pub requests: Vec<bool>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initial register values.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut page = Page::default();
        if let ModelConfig::Led { subtype, control } = cfg {
            page[4] = TRILED_TYPE;
            page[5] = subtype;
            page[TRILED_REG_EN_CTL] = control;
        }
        Self {
            cfg,
            page,
            armed: false,
            requests: Vec::new(),
        }
    }
    /// Firmware settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Raw byte.
    pub fn reg(&self, r: u8) -> u8 {
        self.page[r]
    }
    /// Enabled sinks in logical order.
    pub fn enabled(&self) -> u8 {
        let ctl = self.page[TRILED_REG_EN_CTL];
        ((ctl & 0x80) >> 7) | ((ctl & 0x40) >> 5) | ((ctl & 0x20) >> 3)
    }
    /// Fail a transport request.
    pub fn inject(&mut self, f: Injection) {
        self.page.inject(f);
    }
    /// Disconnect this peripheral.
    pub fn vanish(&mut self) {
        self.page.vanish();
    }
}
impl Target for Model {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.page.access(offset, data)? && self.cfg == ModelConfig::Pbs {
            match offset {
                PBS_ARG => self.armed = false,
                PBS_TRIG_CLR => self.armed = self.page[offset] == 1,
                PBS_TRIG_SET => {
                    if !self.armed || self.page[offset] != 1 {
                        return Err(Kind::Device);
                    }
                    self.armed = false;
                    let value = match self.page[PBS_ARG] {
                        PBS_ENABLE => true,
                        PBS_DISABLE => false,
                        _ => return Err(Kind::Invalid),
                    };
                    self.requests.push(value);
                }
                _ => (),
            }
        }
        Ok(())
    }
}
/// Install LED and optional PBS targets on an existing PWM test bus.
pub fn attach(b: &mut TargetBus, dual: bool) {
    if dual {
        b.attach(
            LED,
            Model::new(ModelConfig::Led {
                subtype: TRILED_SUBTYPE_LED2H0L12,
                control: 0x11,
            }),
        );
        b.attach(PBS, Model::new(ModelConfig::Pbs));
    } else {
        b.attach(LED, Model::default());
    }
}
