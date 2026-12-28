//! Shared memory pages of ADC5 Gen3 and Gen4 with their firmware.
use hw::error::Kind;
use qcom_vadc::{Calibration, Channel, Sampling, mailbox::Model};
use spmi::{Data, Peripheral};
use spmi_model::{Target, TargetBus};

/// The two ADC pages of PMK8850.
pub const SDAMS: [Peripheral; 2] = [
    Peripheral::new(0, 0x90).unwrap(),
    Peripheral::new(0, 0x91).unwrap(),
];
/// A die sensor of a PMIC on the second bus of a Gen4 system, or of a
/// PMIC on the only bus of a Gen3 one.
pub const fn input(model: Model) -> Channel {
    Channel {
        id: match model {
            Model::Gen3 => 0x703,
            Model::Gen4 => 0x2703,
        },
        calibration: Calibration::Absolute,
        fresh: false,
        settle_us: 15,
        sampling: Sampling {
            decimation: 340,
            average: 1,
        },
    }
}
/// Firmware faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trouble {
    /// Never take a doorbell.
    Deaf,
    /// Take requests but never finish a conversion.
    Stall,
    /// Fail the next conversion.
    Conversion,
    /// Lose the next write at this offset.
    Ignore(u8),
    /// Fail the next transfer at this offset.
    Fail(u8),
}
/// A periodic measurement as requested: SID, mux, timer, enables, low and
/// high threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Watch {
    /// Slave and bus byte.
    pub sid: u8,
    /// Input.
    pub mux: u8,
    /// Interval selector.
    pub timer: u8,
    /// CH_EN.
    pub enables: u8,
    /// Low threshold.
    pub low: u16,
    /// High threshold.
    pub high: u16,
}
/// One page.
pub struct Sdam {
    /// Memory as seen on the bus.
    pub regs: [u8; 256],
    /// Periodic measurements by slot.
    pub watches: [Option<Watch>; 8],
    /// Virtual channels converted at once, in order.
    pub conversions: Vec<u16>,
    /// Code of the next immediate conversion.
    pub sample: u16,
    /// Status reads before a doorbell is taken and a conversion ends.
    pub polls: u8,
    presence: sim::Presence,
    busy: u8,
    converting: Option<u8>,
    trouble: Option<Trouble>,
}
impl Sdam {
    /// Idle firmware.
    pub fn new(sample: u16) -> Self {
        let mut regs = [0; 256];
        regs[0x45] = 1;
        Self {
            regs,
            watches: [None; 8],
            conversions: Vec::new(),
            sample,
            polls: 1,
            presence: sim::Presence::new(256),
            busy: 0,
            converting: None,
            trouble: None,
        }
    }
    /// Remove the page.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, trouble: Option<Trouble>) {
        self.trouble = trouble;
    }
    /// Finish one periodic measurement with this code.
    pub fn measure(&mut self, slot: u8, code: u16) {
        let Some(w) = self.watches[usize::from(slot)] else {
            return;
        };
        let at = 0x5c + 2 * usize::from(slot);
        self.regs[at..at + 2].copy_from_slice(&code.to_le_bytes());
        if w.enables & 1 != 0 && code < w.low {
            self.regs[0x49] |= 1 << slot;
        }
        if w.enables & 2 != 0 && code > w.high {
            self.regs[0x48] |= 1 << slot;
        }
    }
    /// Stop a periodic measurement on a converter fault.
    pub fn fault(&mut self, slot: u8) {
        self.watches[usize::from(slot)] = None;
        self.regs[0x46] |= 0x80;
        self.regs[0x6e] |= 1 << slot;
    }
    /// The firmware takes the page after a doorbell.
    fn take(&mut self) {
        self.regs[0xe5] = 0;
        self.regs[0x45] = 1;
        for (clear, status) in [(0x4b, 0x4a), (0x4c, 0x48), (0x4d, 0x49), (0x4e, 0x6e)] {
            self.regs[status] &= !self.regs[clear];
            self.regs[clear] = 0;
        }
        if self.regs[0x6e] == 0 {
            self.regs[0x46] &= !0x80;
        }
        let [sid, slot, timer, _, _, mux, _, enables, l0, l1, h0, h1] =
            self.regs[0x4f..0x5b].try_into().unwrap();
        if slot & 0x80 == 0 {
            return;
        }
        let slot = slot & 7;
        self.watches[usize::from(slot)] = None;
        match timer {
            0 => {}
            1 => {
                self.conversions.push(u16::from(sid) << 8 | u16::from(mux));
                self.converting = Some(self.polls);
            }
            _ => {
                self.watches[usize::from(slot)] = Some(Watch {
                    sid,
                    mux,
                    timer,
                    enables,
                    low: u16::from_le_bytes([l0, l1]),
                    high: u16::from_le_bytes([h0, h1]),
                });
            }
        }
    }
    /// Work done by the firmware between two transfers.
    fn step(&mut self, offset: u8) {
        if offset == 0x45 && self.regs[0xe5] & 1 != 0 && self.trouble != Some(Trouble::Deaf) {
            if self.busy == 0 {
                self.take();
            } else {
                self.busy -= 1;
            }
        }
        if offset != 0x46 {
            return;
        }
        // A conversion ends some looks after its doorbell.
        if self.regs[0xe5] & 1 != 0 && self.trouble != Some(Trouble::Deaf) {
            self.take();
        }
        match self.converting {
            Some(0) => match self.trouble {
                Some(Trouble::Stall) => {}
                Some(Trouble::Conversion) => {
                    self.trouble = None;
                    self.converting = None;
                    self.fault(0);
                }
                _ => {
                    self.converting = None;
                    self.regs[0x5c..0x5e].copy_from_slice(&self.sample.to_le_bytes());
                    self.regs[0x46] |= 1;
                    self.regs[0x4a] |= 1;
                }
            },
            Some(n) => self.converting = Some(n - 1),
            None => {}
        }
    }
}
impl Target for Sdam {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if !self.presence.is_present() {
            return Err(Kind::Gone);
        }
        if self.trouble == Some(Trouble::Fail(offset)) {
            self.trouble = None;
            return Err(Kind::Device);
        }
        let i = usize::from(offset);
        let end = i + data.len();
        match data {
            Data::Read(out) => {
                self.step(offset);
                out.copy_from_slice(self.regs.get(i..end).ok_or(Kind::Invalid)?);
            }
            Data::Write(v) => {
                if self.trouble == Some(Trouble::Ignore(offset)) {
                    self.trouble = None;
                    return Ok(());
                }
                self.regs
                    .get_mut(i..end)
                    .ok_or(Kind::Invalid)?
                    .copy_from_slice(v);
                if offset == 0xe5 && v[0] & 1 != 0 {
                    self.regs[0x45] = 0x80;
                    self.busy = self.polls;
                }
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        u8::from(
            self.presence.is_present()
                && (self.regs[0x48] | self.regs[0x49] | self.regs[0x4a] | self.regs[0x6e]) != 0,
        )
    }
}
/// Both pages on an ideal bus.
pub fn sdams() -> TargetBus {
    let mut bus = TargetBus::default();
    for page in SDAMS {
        bus.attach(page, Sdam::new(0x2580));
    }
    bus
}
