//! Registers and bit fields.
//!
//! linux: tfa986x_tfafieldnames.h, tfa9873_tfafieldnames.h,
//! tfa9874_tfafieldnames.h, tfa_dsp_v6.c.

/// A bit field of a 16-bit register, in the container's encoding:
/// address in bits 15:8, lowest bit in 7:4 and width less one in 3:0.
/// linux: nxpTfaBfEnum_t, tfa_set_bf_v6.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Field(pub u16);
impl Field {
    /// Register address.
    pub const fn address(self) -> u8 {
        (self.0 >> 8) as u8
    }
    /// Lowest bit.
    pub const fn shift(self) -> u32 {
        (self.0 >> 4 & 0xf) as u32
    }
    /// Bits of the register the field covers. A field that runs past the
    /// top bit is cut there.
    pub const fn mask(self) -> u16 {
        ((((1u32 << ((self.0 & 0xf) + 1)) - 1) << self.shift()) & 0xffff) as u16
    }
    /// The field's value in a register.
    pub const fn get(self, register: u16) -> u16 {
        (register & self.mask()) >> self.shift()
    }
    /// The register with the field replaced. Excess value bits are dropped.
    pub const fn set(self, register: u16, value: u16) -> u16 {
        let bits = ((value as u32) << self.shift()) as u16;
        (register & !self.mask()) | (bits & self.mask())
    }
}

/// Device identity.
pub const REVISION: u8 = 0x03;
/// Device version of the parts whose identity starts with 0x98.
pub const VERSION: u8 = 0x06;
/// Key that reveals the lock registers.
pub const HIDE: u8 = 0x0f;
/// Value of [`HIDE`] that reveals them.
pub const REVEAL: u16 = 0x5a6b;
/// Key 1.
pub const KEY1: u8 = 0xa0;
/// Key 2.
pub const KEY2: u8 = 0xa1;
/// Value of [`KEY2`] that opens it.
pub const KEY2_OPEN: u16 = 0x5a;
/// Source of the key 1 value.
pub const KEY1_SEED: u8 = 0xfb;
/// Memory copy command.
pub const COPY: u8 = 0xa3;
/// First register of the row to copy.
pub const COPY_HIGH: u8 = 0xa7;
/// Second register of the row to copy.
pub const COPY_LOW: u8 = 0xa8;
/// Starts a copy. The row number is in the low bits.
pub const COPY_START: u16 = 0x10;

/// Power-down.
pub const PWDN: Field = Field(0x0000);
/// Register reset, clears itself.
pub const I2CR: Field = Field(0x0010);
/// Amplifier on.
pub const AMPE: Field = Field(0x0030);
/// Settings are complete.
pub const MANSCONF: Field = Field(0x0120);
/// Sample rate code.
pub const AUDFS: Field = Field(0x0203);

/// Calibration is stored once.
pub const MTPOTC: u16 = 1;
/// A calibration has been stored.
pub const MTPEX: u16 = 2;
/// Resonance code, bits 15:7 of register 0xf0.
pub const CUSTINFO: Field = Field(0xf078);
/// Calibration flags and resonance.
pub const MTP0: u8 = 0xf0;
/// Coil resistance at 25 °C in milliohms.
pub const R25C: u8 = 0xf5;

/// TFA986x: gain of the low-noise mode.
pub const LNM: Field = Field(0x7ce1);
/// TFA986x: the low-power mode is active.
pub const LPMS: Field = Field(0x1130);
/// TFA986x: supplied by two cells in series.
pub const DUALCELL: Field = Field(0x5bf0);

/// Fields whose place depends on the variant.
#[derive(Debug)]
pub struct Map {
    /// Manager state.
    pub state: Field,
    /// Clocks stable.
    pub clocks: Field,
    /// PLL locked.
    pub pll: Field,
    /// Amplifier switching.
    pub amp: Field,
    /// Temperature is in range.
    pub temperature: Field,
    /// Supply is above the minimum.
    pub undervoltage: Field,
    /// Supply is below the maximum.
    pub overvoltage: Field,
    /// Output current was limited.
    pub overcurrent: Field,
    /// The bit clock was lost.
    pub no_clock: Field,
    /// Serial port framing error.
    pub tdm: Field,
    /// Internal oscillator control in power-down.
    pub oscillator: Field,
    /// Fractional delay of the sense signals.
    pub delay: Field,
    /// Host scratch: profile number plus one.
    pub profile: Field,
    /// Host scratch: volume step plus one.
    pub step: Field,
    /// Supply dropped out. TFA986x only.
    pub brownout: Option<Field>,
    /// Memory protection release.
    pub open_memory: Option<Field>,
    /// Memory busy.
    pub memory_busy: Option<Field>,
}
/// linux: tfa986x_tfafieldnames.h.
pub const TFA986X: Map = Map {
    state: Field(0x1203),
    clocks: Field(0x1100),
    pll: Field(0x1170),
    amp: Field(0x1190),
    temperature: Field(0x1010),
    undervoltage: Field(0x1020),
    overvoltage: Field(0x1030),
    overcurrent: Field(0x1040),
    no_clock: Field(0x1050),
    tdm: Field(0x1120),
    oscillator: Field(0x0460),
    delay: Field(0x0256),
    profile: Field(0xe00f),
    step: Field(0xe10f),
    brownout: Some(Field(0x1300)),
    open_memory: None,
    memory_busy: None,
};
/// linux: tfa9873_tfafieldnames.h.
pub const TFA9873: Map = Map {
    state: Field(0x1433),
    clocks: Field(0x1060),
    pll: Field(0x1160),
    amp: Field(0x11d0),
    temperature: Field(0x1020),
    undervoltage: Field(0x1040),
    overvoltage: Field(0x1380),
    overcurrent: Field(0x1030),
    no_clock: Field(0x1080),
    tdm: Field(0x10a0),
    oscillator: Field(0x0460),
    delay: Field(0x0255),
    profile: Field(0xe00f),
    step: Field(0xe10f),
    brownout: None,
    open_memory: Some(Field(0x01e0)),
    memory_busy: Some(Field(0x1070)),
};
/// linux: tfa9874_tfafieldnames.h.
pub const TFA9874: Map = Map {
    clocks: Field(0x1170),
    no_clock: Field(0x1070),
    tdm: Field(0x1060),
    oscillator: Field(0x0140),
    profile: Field(0xee0f),
    step: Field(0xef0f),
    memory_busy: Some(Field(0x11c0)),
    ..TFA9873
};
/// TFA9873: frame-synchronised clock divider.
pub const FSSYNCEN: Field = Field(0x0480);
