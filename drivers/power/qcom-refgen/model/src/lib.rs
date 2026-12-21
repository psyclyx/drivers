//! Split control and Kona reference generator register models.
#![forbid(unsafe_code)]
use qcom_refgen::{
    Config,
    regs::{REFGEN_REG_BG_CTRL, REFGEN_REG_BIAS_EN, REFGEN_REG_PWRDWN_CTRL5},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Raw starting state.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Register layout.
    pub layout: Config,
    /// Initial bandgap or Kona power word.
    pub control: u32,
    /// Initial bias word.
    pub bias: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            layout: Config::Split,
            control: 0x45,
            bias: 0x26,
        }
    }
}
/// Hardware ignores writes to one set of fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Hold bias state.
    Bias,
    /// Hold control state.
    Control,
}
/// Mapping exposes just the selected layout.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    control: u32,
    bias: u32,
    fault: Option<Fault>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Build with firmware fields already programmed.
    pub const fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x84),
            cfg,
            control: cfg.control,
            bias: cfg.bias,
            fault: None,
        }
    }
    /// Original setup.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject or withdraw a write lock.
    pub fn inject(&mut self, f: Option<Fault>) {
        self.fault = f;
    }
    /// Remove the reference generator.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        match self.cfg.layout {
            Config::Split if offset == REFGEN_REG_BIAS_EN.offset => self.bias,
            Config::Split if offset == REFGEN_REG_BG_CTRL.offset => self.control,
            Config::Kona if offset == REFGEN_REG_PWRDWN_CTRL5.offset => self.control,
            _ => u32::MAX,
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, offset: usize, value: u32) {
        if self.cfg.layout == Config::Split && offset == REFGEN_REG_BIAS_EN.offset {
            if self.fault != Some(Fault::Bias) {
                self.bias = value;
            }
        } else if self.fault != Some(Fault::Control)
            && (self.cfg.layout == Config::Split && offset == REFGEN_REG_BG_CTRL.offset
                || self.cfg.layout == Config::Kona && offset == REFGEN_REG_PWRDWN_CTRL5.offset)
        {
            self.control = value;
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
