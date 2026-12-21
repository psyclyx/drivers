//! LN8411 register target with protected writes, timed conversions,
//! input insertion, comparator events and programmable ADC readings.
#![forbid(unsafe_code)]
use hw::{Instant, time::ms};
use i2c_model::{Indexed, Registers, TargetBus};
use ln8411::{
    Adc, Config, Ratio, Source, Timeouts,
    direct::{Supply, Target},
    regs::{
        A1_WORKAROUND, ADC_CFG_2, ADC_CTRL, ADC_DONE, ALARM_CTRL, BC_STS_C, CFG_1, CFG_10,
        COMP_FLAG0, COMP_FLAG1, CP_EN, CTRL1, CTRL4, DEVICE_ID, FLT_FLAG, FLT_MASK, IBUS_OCP,
        INT_FLAG, INT_MASK, INT_MASK_2, INT_STAT, LION_COMP_CTRL_1, LION_COMP_CTRL_2,
        LION_COMP_CTRL_4, LION_CTRL, OVERRIDE, OVPGATE_CTRL_0, PAUSE_ADC, QB_EN, REG_49, RESET,
        SC_DITHER_CTRL, SYS_STS, TEST_MODE_CTRL,
    },
};
/// Synthetic fixture.
pub const CONFIG: Config = Config {
    addr: i2c::Addr::new(0x64),
    device_id: 0x42,
    revision: None,
    si_fet_drive: true,
    battery_ovp_uv: 4_525_000,
    battery_ocp_ua: 12_000_000,
    adc: Adc {
        usb: false,
        wireless: false,
        battery_current: false,
        thermistor: false,
    },
    timeouts: Timeouts::LINUX,
};
/// A synthetic PPS contract.
pub const USB: Supply = Supply {
    source: Source::Usb,
    min_uv: 5_000_000,
    max_uv: 11_000_000,
    max_ua: 3_000_000,
    max_uw: 30_000_000,
};
/// Desired charge settings.
pub const TARGET: Target = Target {
    ratio: Ratio::Two,
    float_uv: 4_350_000,
    input_ua: 2_000_000,
    topoff_ua: 500_000,
};
/// Power-on conditions.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// DEVICE_ID.
    pub id: u8,
    /// Revision nibble.
    pub revision: u8,
    /// Power source present.
    pub inserted: Option<Source>,
    /// Never flag a completed conversion.
    pub stuck_adc: bool,
    /// Remain in standby.
    pub stuck_pump: bool,
    /// Read zero from SYS_STS.
    pub zero_status: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: CONFIG.device_id,
            revision: 2,
            inserted: Some(Source::Usb),
            stuck_adc: false,
            stuck_pump: false,
            zero_status: false,
        }
    }
}
/// A simulated chip.
pub struct Pump {
    /// Current byte register file.
    pub reg: [u8; 256],
    /// Ordered acknowledged writes.
    pub writes: Vec<(u8, u8)>,
    /// Reject one write to the given register.
    pub reject: Option<u8>,
    /// Drop one acknowledged write to the given register.
    pub discard: Option<u8>,
    /// Applied stimuli.
    pub cfg: ModelConfig,
    now: Instant,
    conversion: Option<Instant>,
    qb: Option<Instant>,
}
impl Pump {
    /// Standby with a 4 V battery and an 8.5 V input.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut pump = Self {
            reg: [0; 256],
            cfg,
            writes: Vec::new(),
            reject: None,
            discard: None,
            now: Instant::ZERO,
            conversion: None,
            qb: None,
        };
        pump.reset();
        pump.channels([1280, 1360, 1360, 0, 3220, 3200, 640, 42, 66]);
        pump
    }
    /// Attach to a synthetic bus.
    pub fn bus(self) -> TargetBus {
        TargetBus::new().with(CONFIG.addr, Indexed::new(self))
    }
    fn reset(&mut self) {
        let mut bytes = [0; 18];
        bytes.copy_from_slice(&self.reg[0x16..0x28]);
        self.reg.fill(0);
        self.reg[0x16..0x28].copy_from_slice(&bytes);
        self.reg[DEVICE_ID as usize] = self.cfg.id;
        self.reg[BC_STS_C as usize] = self.cfg.revision << 4;
        self.reg[SYS_STS as usize] = 2;
        self.reg[CFG_1 as usize] = 8;
        self.reg[INT_STAT as usize] = match self.cfg.inserted {
            None => 0,
            Some(Source::Usb) => 1,
            Some(Source::Wireless) => 2,
        };
        self.conversion = None;
        self.qb = None;
    }
    /// Move the physical input, preserving the other status bits and
    /// latching edges even while the parent is masked.
    pub fn insert(&mut self, source: Option<Source>) {
        self.cfg.inserted = source;
        let bits = match source {
            None => 0,
            Some(Source::Usb) => 1,
            Some(Source::Wireless) => 2,
        };
        let old = self.get(INT_STAT);
        self.reg[INT_FLAG as usize] |= (old ^ bits) & 3;
        self.reg[INT_STAT as usize] = (old & !3) | bits;
    }
    /// Replace stimulus unless the ADC bank is held.
    pub fn channels(&mut self, raw: [u16; 9]) {
        if self.reg[ADC_CFG_2 as usize] & PAUSE_ADC == 0 {
            for (i, x) in raw.into_iter().enumerate() {
                self.reg[22 + i * 2..24 + i * 2].copy_from_slice(&x.to_be_bytes());
            }
        }
    }
    /// Register value without read-to-clear side effects.
    pub fn get(&self, r: u8) -> u8 {
        self.reg[usize::from(r)]
    }
    fn pump(&mut self, v: u8) -> bool {
        if v & CP_EN == 0 {
            self.reg[SYS_STS as usize] = 2;
            if v & QB_EN == 0 {
                self.qb = None;
            } else if self.qb.is_none() {
                self.qb = Some(self.now);
            }
            return true;
        }
        if v & QB_EN == 0 || self.qb.is_none_or(|when| self.now.since(when) < ms(30)) {
            return false;
        }
        let code = self.get(CTRL4) & 7;
        let source = match v & 0x18 {
            8 => self.get(INT_STAT) & 1 != 0,
            16 => self.get(INT_STAT) & 2 != 0,
            _ => false,
        };
        let valid = match code {
            0 => source && self.get(IBUS_OCP) == 14,
            1 => source && self.get(IBUS_OCP) == 4,
            5 => self.get(IBUS_OCP) == 5 && self.get(REG_49) & 128 != 0 && self.get(CFG_1) & 8 == 0,
            _ => false,
        };
        let trimmed = self.cfg.revision != 1 || code == 0 || self.get(A1_WORKAROUND) & 2 != 0;
        if valid && trimmed && !self.cfg.stuck_pump {
            self.reg[SYS_STS as usize] = if code == 0 { 0xe0 } else { 0xc8 };
        }
        true
    }
}
impl Registers<1> for Pump {
    fn read(&mut self, r: u8) -> [u8; 1] {
        let v = self.get(r);
        if matches!(r, INT_FLAG | FLT_FLAG | COMP_FLAG0 | COMP_FLAG1) {
            self.reg[usize::from(r)] = 0;
        }
        if r == SYS_STS && self.cfg.zero_status {
            return [0];
        }
        if (22..40).contains(&r) && self.get(ADC_CFG_2) & PAUSE_ADC == 0 {
            return [0xff];
        }
        [v]
    }
    fn write(&mut self, r: u8, [mut v]: [u8; 1]) -> bool {
        if self.reject == Some(r) {
            self.reject = None;
            return false;
        }
        if self.discard == Some(r) {
            self.discard = None;
            return true;
        }
        if matches!(
            r,
            CFG_1
                | REG_49
                | CFG_10
                | ALARM_CTRL
                | ADC_CFG_2
                | SC_DITHER_CTRL
                | LION_COMP_CTRL_1
                | LION_COMP_CTRL_2
                | LION_COMP_CTRL_4
                | OVPGATE_CTRL_0
                | A1_WORKAROUND
        ) && self.get(LION_CTRL) != OVERRIDE
        {
            return false;
        }
        if r == TEST_MODE_CTRL && self.get(LION_CTRL) != RESET {
            return false;
        }
        if r == CTRL1 && !self.pump(v) {
            return false;
        }
        self.writes.push((r, v));
        match r {
            TEST_MODE_CTRL if v & 1 != 0 => {
                self.reset();
                return true;
            }
            ADC_CTRL => {
                self.conversion =
                    (v & 128 != 0 && !self.cfg.stuck_adc).then_some(self.now + ms(350));
            }
            ADC_CFG_2 => v &= 0x7f,
            INT_MASK_2 if v & 0xc0 == 0xc0 => {
                for flag in [INT_FLAG, FLT_FLAG, COMP_FLAG0, COMP_FLAG1] {
                    self.reg[usize::from(flag)] = 0;
                }
            }
            _ => (),
        }
        self.reg[usize::from(r)] = v;
        true
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        if self.conversion.is_some_and(|at| now >= at) {
            self.reg[COMP_FLAG1 as usize] |= ADC_DONE;
            self.conversion = None;
        }
        self.conversion
    }
    fn irq_asserted(&self) -> bool {
        self.get(INT_FLAG) & !self.get(INT_MASK) != 0
            || self.get(FLT_FLAG) & !self.get(FLT_MASK) != 0
            || self.get(COMP_FLAG0) != 0
            || self.get(COMP_FLAG1)
                & if self.get(ADC_CTRL) & 8 == 0 {
                    255
                } else {
                    !ADC_DONE
                }
                != 0
    }
}
