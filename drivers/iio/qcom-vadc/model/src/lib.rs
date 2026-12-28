//! SPMI ADC requests, threshold banks and TM7 handshake.
#![forbid(unsafe_code)]
pub mod mailbox;
use hw::error::Kind;
use qcom_vadc::{Calibration, Channel, Config, Generation, Sampling, Timeouts, Window};
use spmi::{Data, Peripheral};
use spmi_model::{Target, TargetBus};

/// ADC5, ADC7, TM5 and TM7 example peripheral addresses.
pub const PAGES: [Peripheral; 4] = [
    Peripheral::new(2, 0x31).unwrap(),
    Peripheral::new(6, 0x31).unwrap(),
    Peripheral::new(2, 0x35).unwrap(),
    Peripheral::new(6, 0x34).unwrap(),
];
/// Fixture settings for a page.
pub const fn config(generation: Generation, monitor: bool) -> Config {
    let i = match generation {
        Generation::Adc5 => 0,
        Generation::Adc7 => 1,
    };
    Config {
        generation,
        page: PAGES[if monitor { i + 2 } else { i }],
        timeouts: Timeouts::LINUX,
    }
}
/// A local or remote measurement.
pub const fn channel(generation: Generation) -> Channel {
    let (id, decimation, average) = match generation {
        Generation::Adc5 => (0x84, 840, 1),
        Generation::Adc7 => (0x244, 340, 8),
    };
    Channel {
        id,
        calibration: Calibration::Absolute,
        fresh: false,
        settle_us: 200,
        sampling: Sampling {
            decimation,
            average,
        },
    }
}
/// Both threshold directions enabled.
pub const WINDOW: Window = Window {
    low: Some(1200),
    high: Some(2400),
    interval: 1,
};
/// Model startup voltage code and EOC delay in reads.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Result code.
    pub sample: u16,
    /// Unsuccessful status reads before completion.
    pub polls: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            sample: 0x3872,
            polls: 1,
        }
    }
}
/// Conversion and handshake faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Never complete the request.
    Stall,
    /// Signal a conversion fault.
    Conversion,
    /// Emit the invalid code.
    Invalid,
    /// Acknowledge the next write at this offset without latching it.
    Ignore(u8),
    /// Fail the next write at this offset.
    Write(u8),
    /// Fail the next held data read.
    Data,
}
/// One converter or monitor page.
pub struct Page {
    /// Observable register state.
    pub regs: [u8; 256],
    /// Latched thresholds and enable byte for each TM slot.
    pub slots: [[u8; 5]; 8],
    cfg: ModelConfig,
    presence: sim::Presence,
    input: u16,
    levels: std::collections::BTreeMap<u16, u16>,
    /// Mux and remote SID combined for each triggered conversion.
    pub conversions: Vec<u16>,
    kind: Generation,
    monitor: bool,
    samples: u8,
    held: Option<[u8; 16]>,
    fault: Option<Fault>,
}
impl Page {
    /// Make a page with eight comparators or a single ADC.
    pub fn new(cfg: ModelConfig, kind: Generation, monitor: bool) -> Self {
        let mut regs = [0; 256];
        regs[0] = 3;
        regs[1] = 5;
        regs[0x0f] = 8;
        Self {
            regs,
            slots: [[0; 5]; 8],
            cfg,
            presence: sim::Presence::new(256),
            input: cfg.sample,
            levels: std::collections::BTreeMap::new(),
            conversions: Vec::new(),
            kind,
            monitor,
            samples: 0,
            held: None,
            fault: None,
        }
    }
    /// Handoff configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove this peripheral.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Change the next single conversion result.
    pub const fn input(&mut self, code: u16) {
        self.input = code;
    }
    /// Hold a specific input at this code across conversions. Use the
    /// same virtual SID and mux ID as the ADC7 channel description.
    pub fn level(&mut self, id: u16, raw: u16) {
        self.levels.insert(id, raw);
    }
    /// Set or clear a hardware fault.
    pub fn inject(&mut self, f: Option<Fault>) {
        self.fault = f;
    }
    /// Set a sample and evaluate both comparators.
    pub fn sample(&mut self, index: u8, value: u16) {
        let Some(&[lo, lo1, hi, hi1, en]) = self.slots.get(usize::from(index)) else {
            return;
        };
        if en & 128 == 0 {
            return;
        }
        let at = 0xa0 + usize::from(index) * 2;
        self.regs[at..at + 2].copy_from_slice(&value.to_le_bytes());
        if en & 1 != 0 && value < u16::from_le_bytes([lo, lo1]) {
            self.regs[10] |= 1 << index;
        }
        if en & 2 != 0 && value > u16::from_le_bytes([hi, hi1]) {
            self.regs[if self.kind == Generation::Adc7 {
                12
            } else {
                11
            }] |= 1 << index;
        }
    }
    fn request(&mut self) {
        self.regs[0x47] = 0;
        if self.monitor {
            if self.kind == Generation::Adc7 {
                let i = usize::from(self.regs[0x41] >> 5);
                self.slots[i].copy_from_slice(&self.regs[0x49..=0x4d]);
                if self.fault != Some(Fault::Stall) {
                    self.regs[0x0d] = 0;
                }
            }
        } else {
            let high = if self.kind == Generation::Adc7 {
                u16::from(self.regs[0x40] & 15) << 8
            } else {
                0
            };
            self.conversions.push(high | u16::from(self.regs[0x44]));
            self.samples = self.cfg.polls;
            self.regs[8] = 2;
        }
    }
}
impl Target for Page {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let i = usize::from(offset);
        let end = i + data.len();
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        if data.is_empty() || end > 256 {
            return Err(Kind::Invalid);
        }
        match data {
            Data::Write(v) => {
                if self.fault == Some(Fault::Ignore(offset)) {
                    self.fault = None;
                    return Ok(());
                }
                if self.fault == Some(Fault::Write(offset)) {
                    self.fault = None;
                    return Err(Kind::Device);
                }
                if self.monitor && self.kind == Generation::Adc7 && offset == 0x48 {
                    self.held = if v[0] & 1 == 0 {
                        None
                    } else {
                        Some(self.regs[0xa0..0xb0].try_into().unwrap())
                    };
                }
                if self.monitor && self.kind == Generation::Adc7 && matches!(offset, 10 | 12) {
                    self.regs[i] &= !v[0];
                    return Ok(());
                }
                self.regs[i..end].copy_from_slice(v);
                if self.monitor && self.kind == Generation::Adc5 && (0x60..0xa0).contains(&offset) {
                    let slot = (i - 0x60) / 8;
                    let base = 0x60 + slot * 8;
                    self.slots[slot][..4].copy_from_slice(&self.regs[base + 1..base + 5]);
                    let en = self.regs[base + 7];
                    self.slots[slot][4] = en;
                    if en & 1 == 0 {
                        self.regs[10] &= !(1 << slot);
                    }
                    if en & 2 == 0 {
                        self.regs[11] &= !(1 << slot);
                    }
                }
                if i <= 0x47 && end > 0x47 && self.regs[0x47] & 128 != 0 {
                    self.request();
                }
            }
            Data::Read(out) => {
                if offset == 8
                    && !self.monitor
                    && self.regs[8] == 2
                    && self.fault != Some(Fault::Stall)
                {
                    if self.samples != 0 {
                        self.samples -= 1;
                    } else {
                        self.regs[8] = if self.fault == Some(Fault::Conversion) {
                            0x81
                        } else {
                            1
                        };
                        let sample = if self.fault == Some(Fault::Invalid) {
                            0x8000
                        } else {
                            self.conversions
                                .last()
                                .and_then(|id| self.levels.get(id))
                                .copied()
                                .unwrap_or(self.input)
                        };
                        self.regs[0x50..0x52].copy_from_slice(&sample.to_le_bytes());
                    }
                }
                if self.monitor && (0xa0..0xb0).contains(&offset) && self.fault == Some(Fault::Data)
                {
                    self.fault = None;
                    return Err(Kind::Device);
                }
                if let Some(held) = self.held
                    && i >= 0xa0
                    && end <= 0xb0
                {
                    out.copy_from_slice(&held[i - 0xa0..end - 0xa0]);
                } else {
                    out.copy_from_slice(&self.regs[i..end]);
                }
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        if !self.presence.is_present() {
            return 0;
        }
        if self.monitor {
            u8::from(self.regs[10] | self.regs[11] | self.regs[12] != 0)
        } else {
            self.regs[8] & 1
        }
    }
}
/// A mixed bus usable by the stand-alone adapter and the PMIC arbiter.
pub fn bus() -> TargetBus {
    let mut bus = TargetBus::default();
    for kind in [Generation::Adc5, Generation::Adc7] {
        for tm in [false, true] {
            bus.attach(
                config(kind, tm).page,
                Page::new(ModelConfig::default(), kind, tm),
            );
        }
    }
    bus
}
