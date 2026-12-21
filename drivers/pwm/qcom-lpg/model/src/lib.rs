//! Duty shadow, pattern memory, ramp triggers and PWM output samples.
#![forbid(unsafe_code)]
use hw::Kind;
use pwm::{Pattern, Signal};
use qcom_lpg::{
    Clock, Config,
    regs::{
        EN_OUT_BIT, EN_RAMP_GEN_MASK, HI_LO_IDX_MASK, LPG_LUT_COUNT_MAX, PATTERN_EN_PAUSE_HI,
        PATTERN_EN_PAUSE_LO, PATTERN_RAMP_LO_TO_HI, PATTERN_RAMP_TOGGLE, PATTERN_REPEAT,
        PWM_SRC_SELECT_MASK, PWM_VALUE_SYNC, REG_ENABLE_CONTROL, REG_HI_INDEX, REG_LO_INDEX,
        REG_LUT_1_LSB, REG_LUT_RAMP_CONTROL, REG_PATTERN_CONFIG, REG_PAUSE_HI_MULTIPLIER,
        REG_PAUSE_LO_MULTIPLIER, REG_PERPH_SUBTYPE, REG_PWM_FREQ_PREDIV_CLK, REG_PWM_SIZE_CLK,
        REG_PWM_SYNC, REG_PWM_VALUE_LSB, REG_PWM_VALUE_MSB, REG_RAMP_STEP_DURATION_LSB,
        REG_RAMP_STEP_DURATION_MSB, SUBTYPE_LPG_LITE,
    },
};
use spmi::{Data, Peripheral};
use spmi_model::{Injection, Page, Target, TargetBus};
/// Test peripheral assignment.
pub const PAGES: [Peripheral; 4] = [
    Peripheral::new(2, 0x80).unwrap(),
    Peripheral::new(2, 0x81).unwrap(),
    Peripheral::new(2, 0x82).unwrap(),
    Peripheral::new(2, 0x7f).unwrap(),
];
/// Synthetic bank with two synchronized channels.
pub const CONFIG: Config<3> = Config {
    pages: [PAGES[0], PAGES[1], PAGES[2]],
    lut: Some(PAGES[3]),
    origin: [0, 0, 12],
    synchronized: 3,
};
/// Five entries with one additional low pause.
pub const WAVE: Signal<'static> = Signal::Modulated {
    period_ns: 1_500_000,
    pattern: Pattern {
        percent: &[0, 25, 50, 75, 100],
        step_ms: 60,
        pause_low: 1,
        pause_high: 0,
        descending: false,
        repeat: true,
        alternate: true,
    },
};
/// One SPMI page, either an output channel or LUT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelConfig {
    /// PWM channel with an initial enable register.
    Channel {
        /// Peripheral sub-type.
        subtype: u8,
        /// Boot enable bits.
        enable: u8,
    },
    /// Shared 47-entry sequence RAM.
    Lut,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::Channel {
            subtype: SUBTYPE_LPG_LITE,
            enable: 0,
        }
    }
}
/// One PMIC peripheral.
pub struct Model {
    cfg: ModelConfig,
    page: Page,
    duty: u16,
    /// Number of shadow duty latches.
    pub syncs: usize,
    /// Ramp-start masks in write order.
    pub triggers: Vec<u8>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Build a peripheral.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut page = Page::default();
        match cfg {
            ModelConfig::Channel { subtype, enable } => {
                page[REG_PERPH_SUBTYPE] = subtype;
                page[REG_ENABLE_CONTROL] = enable;
                page[REG_PWM_SIZE_CLK] = 0x80;
            }
            ModelConfig::Lut => {
                for i in 0..LPG_LUT_COUNT_MAX {
                    page[REG_LUT_1_LSB + 2 * i + 1] = 0x80;
                }
            }
        }
        Self {
            cfg,
            page,
            duty: 0,
            syncs: 0,
            triggers: Vec::new(),
        }
    }
    /// Initial page contents.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Read a byte without side effects.
    pub fn reg(&self, offset: u8) -> u8 {
        self.page[offset]
    }
    /// Fail one operation.
    pub fn inject(&mut self, f: Injection) {
        self.page.inject(f);
    }
    /// Disconnect from SPMI.
    pub fn vanish(&mut self) {
        self.page.vanish();
    }
    /// Inspect a LUT value.
    pub fn entry(&self, index: u8) -> Option<u16> {
        if self.cfg != ModelConfig::Lut || index >= LPG_LUT_COUNT_MAX {
            return None;
        }
        let r = REG_LUT_1_LSB + index * 2;
        Some(u16::from_le_bytes([self.page[r], self.page[r + 1] & 1]))
    }
    /// Sample the running duty or LUT index for an elapsed time since trigger.
    fn sample(&self, ms: u64) -> Option<(Clock, Value)> {
        let ctl = self.page[REG_ENABLE_CONTROL];
        if ctl & EN_OUT_BIT == 0 || !self.page.present() {
            return None;
        }
        let clock = Clock::decode(
            self.page[REG_PERPH_SUBTYPE],
            self.page[REG_PWM_SIZE_CLK],
            self.page[REG_PWM_FREQ_PREDIV_CLK],
        )?;
        if ctl & PWM_SRC_SELECT_MASK != 0 {
            return Some((clock, Value::Fixed(self.duty)));
        }
        if ctl & EN_RAMP_GEN_MASK == 0 {
            return None;
        }
        let step = u16::from_le_bytes([
            self.page[REG_RAMP_STEP_DURATION_LSB],
            self.page[REG_RAMP_STEP_DURATION_MSB],
        ]);
        let ticks = ms.checked_div(u64::from(step))?;
        let low = self.page[REG_LO_INDEX] & HI_LO_IDX_MASK;
        let high = self.page[REG_HI_INDEX] & HI_LO_IDX_MASK;
        if high >= LPG_LUT_COUNT_MAX || low > high {
            return None;
        }
        let bits = self.page[REG_PATTERN_CONFIG];
        let mut walk = Vec::new();
        let mut add = |idx| {
            let pause = if idx == low && bits & PATTERN_EN_PAUSE_LO != 0 {
                self.page[REG_PAUSE_LO_MULTIPLIER]
            } else if idx == high && bits & PATTERN_EN_PAUSE_HI != 0 {
                self.page[REG_PAUSE_HI_MULTIPLIER]
            } else {
                0
            };
            walk.extend(core::iter::repeat_n(idx, usize::from(pause) + 1));
        };
        if bits & PATTERN_RAMP_LO_TO_HI == 0 {
            for idx in (low..=high).rev() {
                add(idx);
            }
            if bits & PATTERN_RAMP_TOGGLE != 0 {
                for idx in low + 1..high {
                    add(idx);
                }
            }
        } else {
            for idx in low..=high {
                add(idx);
            }
            if bits & PATTERN_RAMP_TOGGLE != 0 {
                for idx in (low + 1..high).rev() {
                    add(idx);
                }
            }
        }
        let count = walk.len() as u64;
        let t = if bits & PATTERN_REPEAT != 0 {
            ticks % count
        } else {
            ticks.min(count - 1)
        };
        Some((clock, Value::Index(walk[t as usize])))
    }
}
enum Value {
    Fixed(u16),
    Index(u8),
}
impl Target for Model {
    fn transfer(&mut self, r: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.page.access(r, data)? {
            match self.cfg {
                ModelConfig::Channel { .. }
                    if r == REG_PWM_SYNC && self.page[r] & PWM_VALUE_SYNC != 0 =>
                {
                    self.duty = u16::from_le_bytes([
                        self.page[REG_PWM_VALUE_LSB],
                        self.page[REG_PWM_VALUE_MSB] & 1,
                    ]);
                    self.syncs += 1;
                    self.page[r] = 0;
                }
                ModelConfig::Lut if r == REG_LUT_RAMP_CONTROL => {
                    self.triggers.push(self.page[r]);
                    self.page[r] = 0;
                }
                _ => {}
            }
        }
        Ok(())
    }
}
/// Sample the clock and active counter value at a time since the last ramp start.
pub fn sample<const N: usize>(
    b: &mut TargetBus,
    cfg: Config<N>,
    i: usize,
    ms: u64,
) -> Option<(Clock, u16)> {
    let (clock, value) = b.target::<Model>(*cfg.pages.get(i)?)?.sample(ms)?;
    let code = match value {
        Value::Fixed(v) => v,
        Value::Index(index) => {
            let lut = b.target::<Model>(cfg.lut?)?;
            if !lut.page.present()
                || i >= 8
                || !lut.triggers.iter().any(|&mask| mask & (1 << i) != 0)
            {
                return None;
            }
            lut.entry(index)?
        }
    };
    Some((clock, code))
}
/// Install a test bank.
pub fn bus() -> TargetBus {
    let mut b = TargetBus::default();
    for page in CONFIG.pages {
        b.attach(page, Model::default());
    }
    b.attach(PAGES[3], Model::new(ModelConfig::Lut));
    b
}
