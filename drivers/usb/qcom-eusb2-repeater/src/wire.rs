//! Tuning registers. linux: EUSB2_TUNE_* and TUNE_*_MASK.
use crate::{Invalid, Result};

/// First tuning register, EUSB2_TUNE_USB2_CROSSOVER.
pub const FIRST: u8 = 0x50;
/// Fields of the registers from [`FIRST`]: crossover, current, full-speed
/// resistance, disconnect, squelch, then slew, equalizer, pre-emphasis and
/// comparator current of the USB 2.0 side, then slew, equalizer and
/// comparator current of the eUSB2 side.
pub const MASKS: [u8; 12] = [7, 15, 7, 7, 7, 3, 3, 7, 3, 3, 3, 3];

/// One tuning register and its value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tune {
    register: u8,
    value: u8,
}
impl Tune {
    /// Check a register and its value. Linux writes any pair of the device
    /// tree. linux: eusb2_repeater_update_seq.
    pub fn new(register: u8, value: u8) -> Result<Self> {
        let mask = register
            .checked_sub(FIRST)
            .and_then(|i| MASKS.get(usize::from(i)));
        match mask {
            Some(mask) if value & !mask == 0 => Ok(Self { register, value }),
            _ => Err(Invalid::Tune(register).into()),
        }
    }
    /// Decode one pair of `qcom,param-override-seq`, which has the value
    /// first.
    pub fn from_cells([value, register]: [u32; 2]) -> Result<Self> {
        let register = u8::try_from(register).map_err(|_| Invalid::Tune(0))?;
        let value = u8::try_from(value).map_err(|_| Invalid::Tune(register))?;
        Self::new(register, value)
    }
    /// Register offset.
    #[must_use]
    pub const fn register(self) -> u8 {
        self.register
    }
    /// Value to write.
    #[must_use]
    pub const fn value(self) -> u8 {
        self.value
    }
}
