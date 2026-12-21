//! Caller-supplied register tuning.
use crate::regs::{
    E_HS_TX_PRE_EMPHASIS_P1, E_RX_ADJUST_PORT1, U_DISCONNECT_SQUELCH_PORT1, U_TX_ADJUST_PORT1,
    UART_PORT1,
};

/// One masked register update. The mask and value are right justified.
/// linux: `eusb_repeater_fill_tune_param` and `eusb_repeater_power_on`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tune {
    /// UART control or USB/eUSB analogue register.
    pub reg: u8,
    /// First bit of the field.
    pub shift: u8,
    /// Unshifted field mask.
    pub mask: u8,
    /// Unshifted setting.
    pub value: u8,
}

impl Tune {
    /// Set every bit of a tune register.
    #[must_use]
    pub const fn byte(reg: u8, value: u8) -> Self {
        Self {
            reg,
            shift: 0,
            mask: 0xff,
            value,
        }
    }

    /// Return the shifted mask and setting if the register and field
    /// belong to the tune bank and fit in one byte.
    #[must_use]
    pub const fn field(self) -> Option<(u8, u8)> {
        if !matches!(self.reg,UART_PORT1 | U_TX_ADJUST_PORT1..=U_DISCONNECT_SQUELCH_PORT1
            |E_HS_TX_PRE_EMPHASIS_P1..=E_RX_ADJUST_PORT1)
            || self.shift >= 8
            || self.mask == 0
            || self.mask > u8::MAX >> self.shift
            || self.value & !self.mask != 0
        {
            return None;
        }
        Some((self.mask << self.shift, self.value << self.shift))
    }

    /// Merge the requested field into the current register.
    #[must_use]
    pub const fn apply(self, old: u8) -> Option<u8> {
        match self.field() {
            Some((mask, bits)) => Some((old & !mask) | bits),
            None => None,
        }
    }
}
