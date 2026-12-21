//! Pin descriptors and pad configuration.
//! linux: pinctrl-lpass-lpi.h and techpack/audio/soc/pinctrl-lpi.c.
use crate::{
    Error, Invalid, Result, Unsupported,
    error::LAYOUT,
    regs::{Control, PADS, SLEW_BYTES},
};
/// LPI bias selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pull {
    /// No bias.
    None = 0,
    /// Pull down.
    Down = 1,
    /// Retain the previous bus state.
    Keeper = 2,
    /// Pull up.
    Up = 3,
}

impl Pull {
    /// Decode the two-bit bias field.
    pub const fn decode(raw: u32) -> Self {
        match raw & 3 {
            0 => Self::None,
            1 => Self::Down,
            2 => Self::Keeper,
            _ => Self::Up,
        }
    }
}
impl From<gpio::Bias> for Pull {
    fn from(b: gpio::Bias) -> Self {
        match b {
            gpio::Bias::None => Self::None,
            gpio::Bias::Down => Self::Down,
            gpio::Bias::Up => Self::Up,
        }
    }
}
/// Pad drive selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// Output disabled.
    Input,
    /// Drive the selected initial level.
    Output(bool),
}

/// Location of one two-bit slew field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slew {
    /// In the pin configuration register above the fixed fields.
    Local(u8),
    /// Word index and bit index in the auxiliary mapping.
    Auxiliary {
        /// Zero-based dword index. A dedicated register uses shift zero.
        word: u16,
        /// Least significant bit of the field.
        shift: u8,
    },
}
impl Slew {
    /// Bit index within the selected dword.
    pub const fn shift(self) -> u8 {
        match self {
            Self::Local(bit) | Self::Auxiliary { shift: bit, .. } => bit,
        }
    }
    /// Check for overlap with fixed fields and out-of-range accesses.
    pub const fn valid(self) -> bool {
        match self {
            Self::Local(bit) => bit >= 10 && bit <= 30,
            Self::Auxiliary { word, shift } => (word as usize) < SLEW_BYTES / 4 && shift <= 30,
        }
    }
    /// Replace only this field, preserving neighboring controls.
    pub const fn insert(self, raw: u32, value: u8) -> Result<u32> {
        if !self.valid() {
            return Err(LAYOUT);
        }
        if value > 3 {
            return Err(Error::Invalid(Invalid::Slew(value)));
        }
        Ok((raw & !(3 << self.shift())) | ((value as u32) << self.shift()))
    }
    /// Extract the configured rate.
    pub const fn extract(self, raw: u32) -> Result<u8> {
        if !self.valid() {
            return Err(LAYOUT);
        }
        Ok(((raw >> self.shift()) & 3) as u8)
    }
    const fn overlaps(self, other: Self) -> bool {
        match (self, other) {
            (Self::Auxiliary { word: a, shift: i }, Self::Auxiliary { word: b, shift: j }) => {
                a == b && i.abs_diff(j) < 2
            }
            _ => false,
        }
    }
}
/// Chip-specific mux and slew information for one logical pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pad {
    /// Physical 4 KiB slot number in the pad mapping.
    pub slot: u8,
    /// Allowed function bit mask, bit zero selects GPIO.
    pub functions: u16,
    /// Optional drive slew control.
    pub slew: Option<Slew>,
}

impl Pad {
    /// True when this pad exposes the selected function.
    pub const fn supports(self, mux: u8) -> bool {
        mux < 16 && self.functions & (1 << mux) != 0
    }
    pub(crate) fn check(self, prior: &[Self], aux: bool) -> Result<()> {
        if self.slot as usize >= PADS
            || self.functions == 0
            || self
                .slew
                .is_some_and(|s| !s.valid() || (!aux && matches!(s, Slew::Auxiliary { .. })))
            || prior.iter().any(|p| {
                p.slot == self.slot || self.slew.zip(p.slew).is_some_and(|(a, b)| a.overlaps(b))
            })
        {
            return Err(LAYOUT);
        }
        Ok(())
    }
}
/// Encode 2 through 16 mA in increments of 2 mA.
pub const fn drive(ma: u8) -> Result<u32> {
    if ma < 2 || ma > 16 || ma & 1 != 0 {
        return Err(Error::Invalid(Invalid::Drive(ma)));
    }
    Ok((ma as u32) / 2 - 1)
}
/// One complete pad configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// Numeric selector, zero for GPIO.
    pub mux: u8,
    /// Electrical bias.
    pub pull: Pull,
    /// Output drive current in mA.
    pub drive_ma: u8,
    /// Enable and initial output level.
    pub direction: Direction,
    /// Slew code from 0 through 3, None to retain.
    pub slew: Option<u8>,
}

impl Settings {
    /// Verify electrical settings and selector against a pad descriptor.
    pub fn check(self, pad: Pad) -> Result<()> {
        if !pad.supports(self.mux) {
            return Err(Error::Unsupported(Unsupported::Function(self.mux)));
        }
        drive(self.drive_ma)?;
        if let Some(v) = self.slew {
            pad.slew
                .ok_or(Error::Unsupported(Unsupported::Slew))?
                .insert(0, v)?;
        }
        Ok(())
    }
    /// Form the fixed configuration word. The optional slew field is
    /// programmed separately. Returns an error for a selector above 15.
    pub const fn control(self, old: u32) -> Result<u32> {
        if self.mux >= 16 {
            return Err(Error::Unsupported(Unsupported::Function(self.mux)));
        }
        let strength = match drive(self.drive_ma) {
            Ok(v) => v,
            Err(e) => return Err(e),
        };
        Ok(Control(old)
            .with(Control::FUNCTION, self.mux as u32)
            .with(Control::PULL, self.pull as u32)
            .with(Control::OUT_STRENGTH, strength)
            .with(
                Control::OE,
                matches!(self.direction, Direction::Output(_)) as u32,
            )
            .0)
    }
}
/// Logical pin and requested configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setting {
    /// Index in the descriptor slice.
    pub pin: u8,
    /// New electrical and mux state.
    pub settings: Settings,
}
