//! Configurable BCL page for direct SPMI and PMIC arbiter simulations.
#![forbid(unsafe_code)]
use hw::Kind;
use qcom_bcl::{
    Config, Limits, Scale,
    regs::{
        BCL_IBAT_HIGH, BCL_IBAT_READ, BCL_IBAT_TOO_HIGH, BCL_IRQ_STATUS, BCL_MONITOR_EN,
        BCL_VBAT_ADC_LOW, BCL_VBAT_COMP_TLOW, BCL_VBAT_CONV_REQ, BCL_VBAT_READ, MONITOR,
    },
    v5::Chip,
};
use spmi::{Data, Peripheral};
use spmi_model::{Interrupts, Ram, Target, TargetBus};
/// Default test peripheral.
pub const PAGE: Peripheral = Peripheral::new(1, 0x28).unwrap();
/// Arbiter page table.
pub const PAGES: [Peripheral; 1] = [PAGE];
/// Shifted threshold configuration.
pub const CONFIG: Config = Config {
    page: PAGE,
    scale: Scale::PMIC5,
};
/// A pair of ordered discharge limits.
pub const LIMITS: Limits = Limits {
    high: Some(3000),
    severe: Some(4100),
};
/// Firmware register values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Voltage ADC enabled.
    pub voltage: bool,
    /// Initial control register.
    pub control: u8,
    /// Initial current comparators.
    pub thresholds: [u8; 2],
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            voltage: true,
            control: 5,
            thresholds: [72, 99],
        }
    }
}
/// One transfer fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Fail the next access at this register.
    Fail(u8),
    /// Ignore the next write at this register.
    Ignore(u8),
}

/// One SPMI peripheral page.
pub struct Model {
    cfg: ModelConfig,
    regs: Ram,
    irq: Interrupts,
    fault: Option<Injection>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Populate the gauge registers and thresholds.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = Ram::default();
        regs.0[BCL_MONITOR_EN as usize] = cfg.control;
        regs.0[BCL_VBAT_CONV_REQ as usize] = u8::from(cfg.voltage);
        regs.0[BCL_IBAT_HIGH as usize..=BCL_IBAT_TOO_HIGH as usize]
            .copy_from_slice(&cfg.thresholds);
        regs.0[BCL_VBAT_ADC_LOW as usize..=BCL_VBAT_COMP_TLOW as usize]
            .copy_from_slice(&[136, 34, 27]);
        let mut m = Self {
            cfg,
            regs,
            irq: Interrupts::new(),
            fault: None,
        };
        m.conversion(24, 77, 3);
        m
    }
    /// Initial state.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate a new conversion or a missing sample.
    pub fn conversion(&mut self, ma_code: i8, mv_code: u8, levels: u8) {
        self.regs.0[BCL_IBAT_READ as usize] = ma_code.cast_unsigned();
        self.regs.0[BCL_VBAT_READ as usize] = mv_code;
        self.regs.0[BCL_IRQ_STATUS as usize] = levels & 7;
        self.sample_lines();
    }
    /// Set a register from the hardware side.
    pub fn set(&mut self, offset: u8, value: u8) {
        self.regs.0[usize::from(offset)] = value;
    }
    /// Finish a conversion with two-byte results.
    pub fn words(&mut self, current: i16, voltage: u16, levels: u8) {
        let [c0, c1] = current.to_le_bytes();
        let [v0, v1] = voltage.to_le_bytes();
        self.conversion(c0.cast_signed(), v0, levels);
        self.set(BCL_IBAT_READ + 1, c1);
        self.set(BCL_VBAT_READ + 1, v1);
    }
    fn sample_lines(&mut self) {
        let active = if self.reg(BCL_MONITOR_EN) & MONITOR != 0 {
            self.reg(BCL_IRQ_STATUS)
        } else {
            0
        };
        self.irq.input(active);
    }
    /// Inspect a register.
    pub fn reg(&self, offset: u8) -> u8 {
        self.regs.0[offset as usize]
    }
    /// Inject a one-shot fault.
    pub fn inject(&mut self, f: Injection) {
        self.fault = Some(f);
    }
}
impl Target for Model {
    fn pending(&self) -> u8 {
        self.irq.pending()
    }
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        match self.fault {
            Some(Injection::Fail(off)) if offset == off => {
                self.fault = None;
                return Err(Kind::Device);
            }
            Some(Injection::Ignore(off)) if offset == off && matches!(data, Data::Write(_)) => {
                self.fault = None;
                return Ok(());
            }
            _ => (),
        }
        if (spmi::irq::RT_STS..=spmi::irq::PENDING_STS).contains(&offset) {
            return self.irq.transfer(offset, data);
        }
        self.regs.transfer(offset, data)?;
        self.sample_lines();
        Ok(())
    }
}
/// A revision 5 page with a wide current ADC, a voltage ADC and firmware
/// trips.
pub fn v5(chip: Chip) -> Model {
    let mut m = Model::default();
    for (offset, value) in [
        (0, 1),
        (1, 5),
        (0x0e, if chip == Chip::PMIH010X { 5 } else { 1 }),
        (0x47, 40),
        (0x4d, 90),
    ] {
        m.set(offset, value);
    }
    for (offset, value) in (0xa2..).zip([1, 2, 3, 4, 5, 6, 0xfe, 0xff, 9, 10, 11]) {
        m.set(offset, value);
    }
    m
}
/// One BCL page on an ideal adapter.
pub fn bus() -> TargetBus {
    TargetBus::default().with(PAGE, Model::default())
}
