//! PMIC5 QG and SDAM register models.
#![forbid(unsafe_code)]
use hw::error::Kind;
use qcom_qg::{Config, Record, Sampling, SleepConfig, Timeouts};
use spmi::{Data, Peripheral};
use spmi_model::{Ram, Target, TargetBus};
/// Gauge page.
pub const PAGE: Peripheral = Peripheral::new(2, 0x48).unwrap();
/// Retention page.
pub const SDAM: Peripheral = Peripheral::new(2, 0xb1).unwrap();
/// Arbiter fixture.
pub const PAGES: [Peripheral; 2] = [PAGE, SDAM];
/// Example PMIC5 probe.
pub const CONFIG: Config = Config {
    page: PAGE,
    clock_adjust: false,
    timeouts: Timeouts::LINUX,
};
/// FIFO parameters.
pub const SAMPLING: Sampling = Sampling {
    length: 6,
    samples: 32,
    interval_ms: 50,
};
/// Sleep thresholds.
pub const SLEEP: SleepConfig = SleepConfig {
    minutes: 14,
    tolerance_uv: 1950,
    length: 2,
    enter_ua: 30_500,
    exit_ua: 61_000,
};
/// Retained measurement fixture.
pub const RECORD: Record = Record {
    percent: 44,
    temperature: -20,
    resistance: 90,
    ocv: 3_810_000,
    current: -123_000,
    seconds: 1_640_001_032,
};
/// Peripheral revision and presence.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// QG ADC subtype.
    pub subtype: u8,
    /// Battery present.
    pub present: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            subtype: 4,
            present: true,
        }
    }
}
/// Fault selected by the test.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Fail the next transfer at a given offset.
    Fail(u8),
    /// Drop a matching write while acknowledging the bus.
    Lost(u8),
    /// Hold ESR or S7 busy.
    Stall,
}
/// QG page with sample and hold semantics.
pub struct Gauge {
    /// Register storage for test stimuli.
    pub regs: [u8; 256],
    fault: Option<Fault>,
}
impl Gauge {
    /// Supply three of four FIFO entries and twelve accumulator samples.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 256];
        regs[4..=10].copy_from_slice(&[13, cfg.subtype, 0, 0, 0x80 | u8::from(cfg.present), 2, 3]);
        regs[0x10] = 8;
        regs[0x51] = 0x1b;
        regs[0x52] = 10;
        regs[0x60] = 0x95;
        regs[0x64] = 0xd4;
        let mut page = Self { regs, fault: None };
        page.accum(12, 19_000, -1000);
        for i in 0..8u8 {
            page.word(0x90 + 2 * i, 20_000 + u16::from(i));
            page.word(0xa0 + 2 * i, 500 + u16::from(i));
        }
        for (reg, value) in [
            (0x70, 21_240),
            (0x74, 21_200),
            (0xcc, 21_115),
            (0x78, 21_000),
            (0x7a, 100),
            (0x7c, 20_850),
            (0x7e, 1100),
            (0x80, 20_170),
            (0x82, 0x8000),
            (0xc0, 20_120),
            (0xc6, 0xfc18),
        ] {
            page.word(reg, value);
        }
        page
    }
    /// Replace one word.
    pub fn word(&mut self, offset: u8, value: u16) {
        let off = usize::from(offset);
        self.regs[off..off + 2].copy_from_slice(&value.to_le_bytes());
    }
    /// Populate signed and unsigned totals.
    pub fn accum(&mut self, count: u8, voltage: u16, current: i16) {
        self.regs[0x8e] = count;
        self.regs[0x88..0x8b]
            .copy_from_slice(&(u32::from(count) * u32::from(voltage)).to_le_bytes()[..3]);
        self.regs[0x8b..0x8e]
            .copy_from_slice(&(i32::from(count) * i32::from(current)).to_le_bytes()[..3]);
    }
    /// Select a fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
}
impl Target for Gauge {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if self.fault == Some(Fault::Fail(offset)) {
            self.fault = None;
            return Err(Kind::Device);
        }
        if data.is_empty() || !spmi::fits(offset, data.len()) {
            return Err(Kind::Invalid);
        }
        let start = usize::from(offset);
        let span = start..start + data.len();
        match data {
            Data::Read(out) => {
                if (offset == 0xc6 && self.regs[0x42] & 1 == 0)
                    || (offset == 0x88 && self.regs[0x41] & 1 == 0)
                {
                    return Err(Kind::Device);
                }
                out.copy_from_slice(&self.regs[span]);
            }
            Data::Write(v) => {
                if matches!(offset, 0x43 | 0x51 | 0x52 | 0x68) && self.regs[0x41] & 1 == 0 {
                    return Err(Kind::Device);
                }
                if self.fault == Some(Fault::Lost(offset)) {
                    self.fault = None;
                    return Ok(());
                }
                if offset == 0x41 && self.regs[0x41] & 1 != 0 && v[0] & 1 == 0 {
                    self.regs[10] &= !0xf;
                    self.regs[0x8e] = 0;
                }
                if offset == 0x40 && v[0] & 8 != 0 {
                    self.regs[8] &= !0x80;
                    if self.fault != Some(Fault::Stall) {
                        self.regs[8] |= 0x80;
                    }
                } else if offset == 0x68 {
                    self.regs[8] &= !16;
                    self.regs[11] = 16;
                    if self.fault != Some(Fault::Stall) {
                        self.regs[8] |= 16;
                        self.regs[11] = 0;
                    }
                } else {
                    self.regs[span].copy_from_slice(v);
                }
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        self.regs[0x10]
    }
}
/// SDAM with optional interrupted write.
#[derive(Default)]
pub struct Store {
    /// Retained page.
    pub ram: Ram,
    /// Fail writes at this offset.
    pub fail: Option<u8>,
}
impl Target for Store {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if matches!(data, Data::Write(_)) && self.fail == Some(offset) {
            return Err(Kind::Device);
        }
        self.ram.transfer(offset, data)
    }
}
/// Targets usable with either the ideal bus or PMIC arbiter.
pub fn bus() -> TargetBus {
    TargetBus::default()
        .with(PAGE, Gauge::new(ModelConfig::default()))
        .with(SDAM, Store::default())
}
