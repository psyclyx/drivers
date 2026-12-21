//! Linux `slg51002.h` and `slg51002-regulator.c`. Register layouts,
//! voltage maps and protected initialization fields.
use crate::{
    Faults, Invalid, LinearRange, Status,
    regs::{
        GPIO1_CTRL, HIGH_TEMP, ILIM, LDO_HP_STARTUP_ILIM, LdoRegs, PWRSEQ_RESOURCE_EN_0,
        PWRSEQ_SLOT_TIME_MAX_CONF_A, PWRSEQ_SLOT_TIME_MIN_UP0, SYSCTL_MATRIX_CONF_A, VOUT_OK,
    },
};

/// Silicon revisions with documented configuration differences.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revision {
    /// Requires current-limit and trim programming on power-up.
    Aa,
    /// GPIO mux writes are available without software test mode.
    Ab,
    /// Retain the hardware defaults and protect GPIO writes.
    Other(u32),
}
impl Revision {
    /// Decode the pattern ID supplied in increasing register order.
    #[must_use]
    pub const fn decode(bytes: [u8; 3]) -> Self {
        match u32::from_le_bytes([bytes[0], bytes[1], bytes[2], 0]) {
            0x00af_da01 => Self::Aa,
            0x00b1_3103 => Self::Ab,
            id => Self::Other(id),
        }
    }
    /// 24-bit ID value.
    #[must_use]
    pub const fn id(self) -> u32 {
        match self {
            Self::Aa => 0x00af_da01,
            Self::Ab => 0x00b1_3103,
            Self::Other(v) => v & 0x00ff_ffff,
        }
    }
}

/// A voltage regulator, independent of any external wiring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Rail {
    /// LDO1.
    Ldo1,
    /// LDO2.
    Ldo2,
    /// LDO3.
    Ldo3,
    /// LDO4.
    Ldo4,
    /// LDO5.
    Ldo5,
    /// LDO6.
    Ldo6,
    /// LDO7.
    Ldo7,
    /// LDO8.
    Ldo8,
}
impl Rail {
    /// All channels in the order of the matrix bits.
    pub const ALL: [Self; 8] = [
        Self::Ldo1,
        Self::Ldo2,
        Self::Ldo3,
        Self::Ldo4,
        Self::Ldo5,
        Self::Ldo6,
        Self::Ldo7,
        Self::Ldo8,
    ];
    /// One-based channel number.
    #[must_use]
    pub const fn number(self) -> u8 {
        self as u8 + 1
    }
    /// Enable bit in MATRIX_CONF_A.
    #[must_use]
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }
    /// Linux LDO register banks are non-contiguous.
    #[must_use]
    pub const fn regs(self) -> LdoRegs {
        let base = match self {
            Self::Ldo1 => 0x2000,
            Self::Ldo2 => 0x2200,
            Self::Ldo3 => 0x2300,
            Self::Ldo4 => 0x2500,
            Self::Ldo5 => 0x2700,
            Self::Ldo6 => 0x2900,
            Self::Ldo7 => 0x3100,
            Self::Ldo8 => 0x3200,
        };
        LdoRegs::at(base, self.number() >= 6)
    }
    /// Available selectors after reading MINV and MAXV.
    #[must_use]
    pub const fn range(self, low: u8, high: u8) -> Option<LinearRange> {
        let r = if self.number() <= 5 {
            LinearRange::new(1_200_000, 0, 255, 10_000)
        } else {
            LinearRange::new(400_000, 0, 255, 5_000)
        };
        r.restricted(low as u16, high as u16)
    }
    /// TRIM2 has a selectable bypass field for these two channels.
    #[must_use]
    pub const fn can_bypass(self) -> bool {
        matches!(self, Self::Ldo5 | Self::Ldo6)
    }
    /// Decode the live state for this rail.
    #[must_use]
    pub const fn status(self, enabled: u8, bypass: u8, raw: u8) -> Status {
        if enabled & self.bit() == 0 {
            Status::Off
        } else if raw & (ILIM | VOUT_OK) != VOUT_OK {
            Status::Error
        } else if self.can_bypass() && bypass & self.bit() != 0 {
            Status::Bypass
        } else {
            Status::On
        }
    }
}

/// Interpretation of the OTP-configured resource matrix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Independent LDOs with four GPIO selector outputs.
    LdoGpio,
    /// Externally configured voltages and GPIO-controlled switches.
    Control,
    /// Matrix bits directly control the eight regulators.
    Ldo,
    /// Four matrix-controlled pads followed by four sequences.
    SequenceGpio,
    /// Eight independent sequence controls.
    Sequence,
}
impl Mode {
    /// Are the matrix bits LDO enables?
    #[must_use]
    pub const fn has_ldos(self) -> bool {
        matches!(self, Self::LdoGpio | Self::Control | Self::Ldo)
    }
    /// Does power-down also need to check GPIO mux outputs?
    #[must_use]
    pub const fn has_switches(self) -> bool {
        matches!(self, Self::LdoGpio | Self::Control)
    }
    /// Resolve a zero-based line offset. Linux `slg51002_ctrl_bit_tbl`
    /// swaps the low and high matrix nibbles for sequence plus GPIO.
    #[inline]
    #[must_use]
    pub const fn route(self, line: u8) -> Option<Route> {
        if line >= 8 {
            return None;
        }
        let mut route = Route {
            register: SYSCTL_MATRIX_CONF_A,
            mask: 1 << line,
            pad: None,
        };
        match self {
            Self::Ldo => return None,
            Self::LdoGpio | Self::Control => {
                if line >= 4 {
                    return None;
                }
                route.register = GPIO1_CTRL + line as u16;
                route.mask = 1;
                if matches!(self, Self::LdoGpio) {
                    route.pad = Some(line);
                }
            }
            Self::SequenceGpio => {
                route.mask = 1 << (line ^ 4);
                if line < 4 {
                    route.pad = Some(line);
                }
            }
            Self::Sequence => {}
        }
        Some(route)
    }
}

/// Location and capabilities of one logical line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Output register.
    pub register: u16,
    /// Output bit.
    pub mask: u8,
    /// Zero-based physical pad when direction is programmable.
    pub pad: Option<u8>,
}

/// A checked masked write to a volatile initialization field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Patch {
    pub(crate) register: u16,
    pub(crate) mask: u8,
    pub(crate) bits: u8,
}
impl Patch {
    /// Construct an override. Forbid OTP, locks, test control, I²C
    /// configuration and unchecked voltage selector writes.
    pub fn masked(register: u16, mask: u8, bits: u8) -> Result<Self, Invalid> {
        let allowed = match register {
            0x110e => 0x07,
            0x1111 => 0x0f,
            0x1112 => 0x1f,
            LDO_HP_STARTUP_ILIM => 0xe0,
            0x1500..=0x1504 | 0x1507..=0x150b | 0x1600..=0x160b | 0x1906..=0x1914 | 0x1916 => 0xff,
            0x1505 | 0x1900..=0x1905 => 0x77,
            0x1700..=0x173f => 0x3f,
            0x1915 => 0x7f,
            _ => ldo_mask(register),
        };
        if mask == 0 || mask & !allowed != 0 || bits & !mask != 0 {
            return Err(Invalid::Patch(register));
        }
        Ok(Self::new(register, mask, bits))
    }
    pub(crate) const fn new(register: u16, mask: u8, bits: u8) -> Self {
        Self {
            register,
            mask,
            bits,
        }
    }
    /// Target address, writable mask and requested bits.
    #[must_use]
    pub const fn fields(self) -> (u16, u8, u8) {
        (self.register, self.mask, self.bits)
    }
    /// Apply to a current register image.
    #[inline]
    #[must_use]
    pub const fn merge(self, value: u8) -> u8 {
        (value & !self.mask) | (self.bits & self.mask)
    }
}

fn ldo_mask(register: u16) -> u8 {
    for rail in Rail::ALL {
        let r = rail.regs();
        if register == r.conf1 || register == r.conf2 {
            return 0x7f;
        }
        if register == r.actual + 1 {
            return 0x1e;
        }
        if rail.can_bypass() && register == r.trim2 {
            return 0x0f;
        }
    }
    0
}

/// One of six hardware sequencing slots. Values are raw timing codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    /// Resource enable slot on power-up.
    pub up: u8,
    /// Resource enable slot on power-down.
    pub down: u8,
    /// Minimum up time.
    pub min_up: u8,
    /// Minimum down time.
    pub min_down: u8,
    /// Maximum up time code, 0..=3.
    pub max_up: u8,
    /// Maximum down time code, 0..=3.
    pub max_down: u8,
}
impl Slot {
    /// Produce patches preserving the neighbouring four-bit timing field.
    #[inline]
    pub const fn patches(self, index: u8) -> Result<[Patch; 4], Invalid> {
        if index >= 6 || self.up > 7 || self.down > 7 || self.max_up > 3 || self.max_down > 3 {
            return Err(Invalid::Slot(index));
        }
        let min = PWRSEQ_SLOT_TIME_MIN_UP0 + 2 * index as u16;
        let shift = (index & 1) * 4;
        Ok([
            Patch::new(
                PWRSEQ_RESOURCE_EN_0 + index as u16,
                0x77,
                self.up | (self.down << 4),
            ),
            Patch::new(min, 0xff, self.min_up),
            Patch::new(min + 1, 0xff, self.min_down),
            Patch::new(
                PWRSEQ_SLOT_TIME_MAX_CONF_A + (index / 2) as u16,
                0xf << shift,
                (self.max_up | (self.max_down << 2)) << shift,
            ),
        ])
    }
}

hw::flags! {
    /// Boot fault history in SYSCTL_FAULT_LOG1.
    pub struct FaultLog(u8){
        /// Over-temperature shutdown.
        OVER_TEMP = 1, "SLG51002_FLT_OVER_TEMP_MASK";
        /// Sequencer crash.
        SEQUENCE = 2, "SLG51002_FLT_POWER_SEQ_CRASH_REQ_MASK";
        /// Reset.
        RESET = 4, "SLG51002_FLT_RST_MASK";
        /// Power-on reset.
        POWER_ON = 5, "SLG51002_FLT_POR_MASK";
    }
}

/// Requested mask bits, with one meaning masked.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct IrqMask {
    /// Suppress current-limit interrupts, one bit per rail.
    pub current: u8,
    /// System event mask. Use `HIGH_TEMP` and `MATRIX_EVENT`.
    pub system: u8,
    /// Suppress OTP CRC events.
    pub otp: bool,
}

/// Accumulated interrupt information. Rail bitfields start with LDO1
/// in the least significant bit. Current, matrix, temperature and CRC
/// events honour their hardware masks.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    /// Rails with an unmasked current-limit event.
    pub over_current: u8,
    /// Rails still in current limit.
    pub limit_live: u8,
    /// Rails with VOUT_OK currently set.
    pub in_regulation: u8,
    /// Latched changes of VOUT_OK, independent of mask.
    pub voltage_changes: u8,
    /// Unmasked system events.
    pub system: u8,
    /// Current system status.
    pub live: u8,
    /// Unmasked OTP CRC event.
    pub otp_crc: bool,
}
impl Events {
    /// Fold a complete register triple into a snapshot.
    #[inline]
    pub fn rail(&mut self, rail: Rail, triple: [u8; 3]) {
        let [event, status, mask] = triple;
        let bit = rail.bit();
        if event & !mask & ILIM != 0 {
            self.over_current |= bit;
        }
        if event & VOUT_OK != 0 {
            self.voltage_changes |= bit;
        }
        self.limit_live = (self.limit_live & !bit) | if status & ILIM != 0 { bit } else { 0 };
        self.in_regulation =
            (self.in_regulation & !bit) | if status & VOUT_OK != 0 { bit } else { 0 };
    }
    /// Unmasked faults relevant to a regulator, including a thermal
    /// warning on active outputs that are regulating.
    #[inline]
    #[must_use]
    pub const fn faults(self, rail: Rail) -> Faults {
        let mut f = Faults::NONE;
        if self.over_current & rail.bit() != 0 {
            f = f.with(Faults::OVER_CURRENT);
        }
        if self.system & HIGH_TEMP != 0 && self.in_regulation & !self.limit_live & rail.bit() != 0 {
            f = f.with(Faults::OVER_TEMP);
        }
        f
    }
}
