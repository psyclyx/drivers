//! TFA986x, TFA9873 and TFA9874 register targets and a container builder.
//!
//! The register model follows the driver sources: the manager states,
//! the keys, the sticky flags and the memory copy. It does not model
//! sound.
#![forbid(unsafe_code)]
pub mod builder;
use gpio::{Gpio, Line};
use i2c_model::{Indexed, Registers};
use tfa98xx::{
    Config, Variant,
    regs::{self, AMPE, Field, I2CR, MANSCONF, PWDN},
};

/// The first amplifier of the production board.
pub const CONFIG: Config = Config::new(i2c::Addr::new(0x34));
/// Its reset line, asserted low.
pub const RESET: Line<u8> = Line {
    pin: 2,
    active_low: true,
};
/// Output levels in order.
#[derive(Default)]
pub struct Outputs {
    /// Physical levels.
    pub trace: Vec<(u8, bool)>,
    /// Fail the next write.
    pub reject: bool,
}
impl Gpio for Outputs {
    type Pin = u8;
    type Error = hw::Kind;
    fn get(&self, p: u8) -> Result<bool, hw::Kind> {
        self.trace
            .iter()
            .rev()
            .find(|t| t.0 == p)
            .map(|t| t.1)
            .ok_or(hw::Kind::Invalid)
    }
    fn set(&mut self, p: u8, value: bool) -> Result<(), hw::Kind> {
        if core::mem::take(&mut self.reject) {
            return Err(hw::Kind::Device);
        }
        self.trace.push((p, value));
        Ok(())
    }
}

/// Silicon and board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Identity register.
    pub revision: u16,
    /// Version register.
    pub version: u16,
    /// Trim registers 0xf0, 0xf3 and 0xf4 of a TFA986x.
    pub trim: [u16; 3],
}
impl ModelConfig {
    /// TFA9865 N3B0, the newest silicon with recommended settings.
    pub const TFA9865: Self = Self {
        revision: 0x9866,
        version: 0x0500,
        trim: [1 << 9, 1 << 11, 0],
    };
    /// TFA9865 MN1A3, the part the stock tuning file of the OnePlus 15
    /// names.
    pub const TFA9865_MN1A3: Self = Self {
        revision: 0x9866,
        version: 0x3000,
        trim: [0, 1 << 11, 0],
    };
    /// TFA9873, second revision.
    pub const TFA9873: Self = Self {
        revision: 0x0b73,
        version: 0,
        trim: [0; 3],
    };
    /// TFA9874, third revision.
    pub const TFA9874: Self = Self {
        revision: 0x0c74,
        ..Self::TFA9873
    };
}

/// One amplifier.
pub struct Amplifier {
    cfg: ModelConfig,
    variant: Variant,
    /// Registers.
    pub regs: [u16; 256],
    /// Applied writes.
    pub writes: Vec<(u8, u16)>,
    /// Writes to a register behind a closed key.
    pub denied: Vec<u8>,
    /// The serial bit clock runs.
    pub bit_clock: bool,
    /// Drop writes to this register, but acknowledge them.
    pub ignore: Option<u8>,
    /// Never leave the running state.
    pub stuck: bool,
    /// Status reads that a memory copy stays busy for.
    pub busy: u32,
    /// Rows programmed.
    pub rows: Vec<u8>,
    raised: u16,
}
const KEY1_SEED: u16 = 0x1234;
impl Amplifier {
    /// Power on.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut s = Self {
            cfg,
            variant: Variant::new(cfg.revision).unwrap_or(Variant::Tfa986x),
            regs: [0; 256],
            writes: Vec::new(),
            denied: Vec::new(),
            bit_clock: true,
            ignore: None,
            stuck: false,
            busy: 0,
            rows: Vec::new(),
            raised: 0,
        };
        for (i, v) in [0xf0, 0xf3, 0xf4].into_iter().zip(cfg.trim) {
            s.regs[i] = v;
        }
        s.clear();
        s
    }
    /// Identity at creation.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Lose everything but the memory rows.
    pub fn clear(&mut self) {
        self.regs[..0xf0].fill(0);
        self.regs[0x00] = 0xf261;
        self.regs[0x02] = 0x0008;
        self.regs[usize::from(regs::REVISION)] = self.cfg.revision;
        self.regs[usize::from(regs::VERSION)] = self.cfg.version;
        self.regs[usize::from(regs::KEY1_SEED)] = KEY1_SEED;
    }
    /// A field's value.
    pub fn field(&self, f: Field) -> u16 {
        f.get(self.regs[usize::from(f.address())])
    }
    /// Raise a sticky alarm of register 0x10.
    pub fn raise(&mut self, f: Field) {
        assert_eq!(f.address(), 0x10);
        self.raised |= f.mask();
    }
    /// The manager state. linux: show_current_state_v6.
    pub fn state(&self) -> u16 {
        let on = |f| self.field(f) == 1;
        if self.stuck {
            9
        } else if on(PWDN) {
            0
        } else if !on(MANSCONF) {
            1
        } else if !self.bit_clock {
            2
        } else if on(AMPE) {
            9
        } else {
            6
        }
    }
    /// The output switches.
    pub fn amplifying(&self) -> bool {
        self.state() == 9
    }
    /// The coil driver is calibrated and safe to run.
    pub fn key1(&self) -> bool {
        self.regs[usize::from(regs::KEY1)] == KEY1_SEED ^ 0x5a
    }
    fn key2(&self) -> bool {
        self.regs[usize::from(regs::KEY2)] == regs::KEY2_OPEN
    }
    fn status(&mut self, address: u8) -> u16 {
        let m = self.variant.map();
        let mut v = 0;
        let mut put = |f: Field, x: bool| {
            if f.address() == address {
                v = f.set(v, u16::from(x));
            }
        };
        let clocks = self.state() >= 6 && self.bit_clock;
        put(m.clocks, clocks);
        put(m.pll, clocks);
        put(m.amp, self.amplifying());
        for f in [m.temperature, m.undervoltage, m.overvoltage] {
            put(f, f.address() != 0x10 || self.raised & f.mask() == 0);
        }
        for f in [m.overcurrent, m.no_clock, m.tdm] {
            put(f, f.address() == 0x10 && self.raised & f.mask() != 0);
        }
        if let Some(f) = m.memory_busy {
            put(f, self.busy > 0);
        }
        if m.state.address() == address {
            v = m.state.set(v, self.state());
        }
        v
    }
}
impl Registers<2> for Amplifier {
    fn read(&mut self, address: u8) -> [u8; 2] {
        let v = if matches!(address, 0x10..=0x14) {
            let v = self.status(address);
            if address == 0x10 && self.variant != Variant::Tfa986x {
                self.raised = 0;
            }
            if self
                .variant
                .map()
                .memory_busy
                .is_some_and(|f| f.address() == address)
            {
                self.busy = self.busy.saturating_sub(1);
            }
            v
        } else {
            self.regs[usize::from(address)]
        };
        v.to_be_bytes()
    }
    fn write(&mut self, address: u8, value: [u8; 2]) -> bool {
        let v = u16::from_be_bytes(value);
        self.writes.push((address, v));
        if self.ignore == Some(address) {
            return true;
        }
        match address {
            regs::REVISION | regs::VERSION | regs::KEY1_SEED | 0x11..=0x14 => {}
            0x10 => self.raised &= !v,
            // The reset bit clears itself, and the rest of the write.
            0x00 if I2CR.get(v) == 1 => self.clear(),
            0x50..=0x9f if !self.key1() => self.denied.push(address),
            0xf0..=0xff if !self.key2() => self.denied.push(address),
            regs::COPY if v & regs::COPY_START != 0 => {
                let open = self
                    .variant
                    .map()
                    .open_memory
                    .is_some_and(|f| self.field(f) == 1);
                if open && self.key2() && self.busy == 0 {
                    self.rows.push((v & 0xf) as u8);
                    self.busy = 2;
                } else {
                    self.denied.push(address);
                }
            }
            _ => self.regs[usize::from(address)] = v,
        }
        true
    }
}
/// Attach to an I²C target bus.
pub fn target(cfg: ModelConfig) -> Indexed<Amplifier, 2> {
    Indexed::new(Amplifier::new(cfg))
}
