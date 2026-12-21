//! Simulated IMEM and PS_HOLD apertures and PON targets.
//! Every change to an enabled reset action is a sequencing failure.
#![forbid(unsafe_code)]
use hw::{Kind, Mmio, RegMap, Window, regmap::RegInfo};
use qcom_pshold::regs::{
    self, PERPH_SUBTYPE, PS_HOLD_RST_CTL, PS_HOLD_RST_CTL_GEN3, RESET_EN, RESIN_S2_CNTL,
    SOFT_RB_SPARE,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};
/// Synthetic primary PMIC.
pub const PRIMARY: Peripheral = Peripheral::new(2, 8).unwrap();
/// Synthetic secondary PMIC.
pub const SECONDARY: Peripheral = Peripheral::new(3, 8).unwrap();
const REASON: usize = 0x10;
/// Independent MMIO mappings.
pub fn windows<M: Mmio>(m: &M) -> (Window<&M>, Window<&M>) {
    (m.window(0), m.window(REASON))
}
/// Combined map for audits.
#[must_use]
pub fn map() -> RegMap {
    static MAP: [RegInfo; 2] = [
        regs::HOLD[0],
        RegInfo {
            offset: REASON,
            ..regs::IMEM[0]
        },
    ];
    &MAP
}
/// Initial retained state.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Retained word at handoff.
    pub word: u32,
    /// PMIC spare register.
    pub spare: u8,
    /// PON peripheral type.
    pub subtype: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            word: 0x1357_2468,
            spare: 0x3b,
            subtype: 4,
        }
    }
}
impl ModelConfig {
    /// One primary and one Gen3 secondary.
    #[must_use]
    pub fn bus(self) -> TargetBus {
        TargetBus::default()
            .with(PRIMARY, Pon::new(self))
            .with(SECONDARY, Pon::new(Self { subtype: 8, ..self }))
    }
}
/// PON page with selective write failure and field ordering checks.
pub struct Pon {
    /// Register bytes.
    pub page: Page,
    /// All successful writes.
    pub writes: Vec<(u8, u8)>,
    /// True while all action changes happened with the route disabled.
    pub valid: bool,
    hold: u8,
}
impl Pon {
    /// Install firmware settings with unrelated bits set.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut page = Page::default();
        page[PERPH_SUBTYPE] = cfg.subtype;
        page[SOFT_RB_SPARE] = cfg.spare;
        let hold = if cfg.subtype >= 8 {
            PS_HOLD_RST_CTL_GEN3
        } else {
            PS_HOLD_RST_CTL
        };
        for reg in [hold, RESIN_S2_CNTL] {
            page[reg] = 0x91;
            page[reg + 1] = 0x99;
        }
        Self {
            page,
            writes: vec![],
            valid: true,
            hold,
        }
    }
    /// Action and enable bytes.
    #[must_use]
    pub fn route(&self) -> [u8; 2] {
        [self.page[self.hold], self.page[self.hold + 1]]
    }
}
impl Target for Pon {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let old = self.page[offset];
        if self.page.access(offset, data)? {
            let v = self.page[offset];
            self.writes.push((offset, v));
            if (offset == self.hold || offset == RESIN_S2_CNTL) && old != v {
                self.valid &= self.page[offset + 1] & RESET_EN == 0;
            }
        }
        Ok(())
    }
}
/// Register assignment fault.
#[derive(Clone, Copy, Debug)]
pub enum Injection {
    /// Drop the next write to IMEM.
    IgnoreReason,
    /// Suppress power loss after PS_HOLD is dropped.
    Stuck,
}
/// Reset logic.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Option<Injection>,
    /// Retained word.
    pub word: u32,
    /// Word visible at each PS_HOLD deassertion.
    pub issued: Vec<u32>,
    /// Power loss was requested and accepted.
    pub reset: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Bind the initial IMEM word.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(REASON + 4),
            fault: None,
            word: cfg.word,
            issued: vec![],
            reset: false,
        }
    }
    /// Profile at boot.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Suppress a register effect.
    pub fn inject(&mut self, event: Injection) {
        self.fault = Some(event);
    }
    /// Remove both apertures.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == REASON {
            self.word
        } else if o == regs::PS_HOLD.offset {
            u32::from(!self.reset)
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == REASON {
            if matches!(self.fault, Some(Injection::IgnoreReason)) {
                self.fault = None;
            } else {
                self.word = v;
            }
        } else if o == regs::PS_HOLD.offset && v == 0 {
            self.issued.push(self.word);
            self.reset = !matches!(self.fault, Some(Injection::Stuck));
        }
    }
}
impl Device for Model {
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
