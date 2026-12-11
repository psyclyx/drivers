//! Line settings ↔ `LCR` (`serial8250_compute_lcr()`).

use crate::regs::Lcr;

/// Word length (`CS5..CS8`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DataBits {
    /// `UART_LCR_WLEN5`.
    Five,
    /// `UART_LCR_WLEN6`.
    Six,
    /// `UART_LCR_WLEN7`.
    Seven,
    /// `UART_LCR_WLEN8`.
    #[default]
    Eight,
}

impl DataBits {
    /// The `WLEN` field value (`UART_LCR_WLEN(bits)`: bits minus five).
    #[inline]
    #[must_use]
    pub const fn wlen(self) -> u8 {
        match self {
            DataBits::Five => 0,
            DataBits::Six => 1,
            DataBits::Seven => 2,
            DataBits::Eight => 3,
        }
    }
    /// From the `WLEN` field (two bits).
    #[inline]
    #[must_use]
    pub const fn from_wlen(wlen: u8) -> Self {
        match wlen & 3 {
            0 => DataBits::Five,
            1 => DataBits::Six,
            2 => DataBits::Seven,
            _ => DataBits::Eight,
        }
    }
    /// Number of data bits.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.wlen() + 5
    }
}

/// Stop bits (`CSTOPB`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StopBits {
    /// One stop bit.
    #[default]
    One,
    /// Two stop bits (1.5 with five data bits: `UART_LCR_STOP`).
    Two,
}

/// Parity (`PARENB`, `PARODD`, `CMSPAR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Parity {
    /// No parity bit.
    #[default]
    None,
    /// Odd parity (`PARENB`, `PARODD`).
    Odd,
    /// Even parity (`PARENB`).
    Even,
    /// Stick parity, bit always 1 (`PARENB | PARODD | CMSPAR`: mark).
    Mark,
    /// Stick parity, bit always 0 (`PARENB | CMSPAR`: space).
    Space,
}

/// Data bits, stop bits and parity: the part of a termios the `LCR` holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LineSettings {
    /// Word length.
    pub data_bits: DataBits,
    /// Stop bits.
    pub stop_bits: StopBits,
    /// Parity.
    pub parity: Parity,
}

impl LineSettings {
    /// 8N1.
    pub const EIGHT_N1: Self = Self {
        data_bits: DataBits::Eight,
        stop_bits: StopBits::One,
        parity: Parity::None,
    };

    /// `serial8250_compute_lcr()`: the `LCR` value (without `DLAB`/`SBC`).
    #[must_use]
    pub fn lcr(self) -> Lcr {
        let mut lcr = self.data_bits.wlen();
        if matches!(self.stop_bits, StopBits::Two) {
            lcr |= Lcr::STOP.mask();
        }
        match self.parity {
            Parity::None => {}
            Parity::Odd => lcr |= Lcr::PARITY.mask(),
            Parity::Even => lcr |= Lcr::PARITY.mask() | Lcr::EPAR.mask(),
            Parity::Mark => lcr |= Lcr::PARITY.mask() | Lcr::SPAR.mask(),
            Parity::Space => lcr |= Lcr::PARITY.mask() | Lcr::EPAR.mask() | Lcr::SPAR.mask(),
        }
        Lcr(lcr)
    }

    /// The settings an `LCR` value encodes (ignoring `DLAB` and `SBC`).
    #[must_use]
    pub fn from_lcr(lcr: Lcr) -> Self {
        let v = lcr.0;
        let parity = if v & Lcr::PARITY.mask() == 0 {
            Parity::None
        } else {
            match (v & Lcr::SPAR.mask() != 0, v & Lcr::EPAR.mask() != 0) {
                (false, false) => Parity::Odd,
                (false, true) => Parity::Even,
                (true, false) => Parity::Mark,
                (true, true) => Parity::Space,
            }
        };
        Self {
            data_bits: DataBits::from_wlen(v & 3),
            stop_bits: if v & Lcr::STOP.mask() != 0 {
                StopBits::Two
            } else {
                StopBits::One
            },
            parity,
        }
    }

    /// Bits per frame on the wire: start + data + parity + stop (with 1.5
    /// stop bits rounded up to 2), what `uart_update_timeout()` counts
    /// through `tty_get_frame_size()`.
    #[must_use]
    pub const fn frame_bits(self) -> u8 {
        let mut n = 1 + self.data_bits.bits();
        if !matches!(self.parity, Parity::None) {
            n += 1;
        }
        n += match self.stop_bits {
            StopBits::One => 1,
            StopBits::Two => 2,
        };
        n
    }

    /// Nanoseconds one frame takes at `baud` (`port->frame_time`).
    #[must_use]
    pub const fn frame_time_ns(self, baud: u32) -> u64 {
        if baud == 0 {
            return 0;
        }
        self.frame_bits() as u64 * 1_000_000_000 / baud as u64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_values() {
        assert_eq!(LineSettings::EIGHT_N1.lcr(), Lcr(0x03));
        let e71 = LineSettings {
            data_bits: DataBits::Seven,
            stop_bits: StopBits::One,
            parity: Parity::Even,
        };
        assert_eq!(e71.lcr(), Lcr(0x1a));
        let o82 = LineSettings {
            data_bits: DataBits::Eight,
            stop_bits: StopBits::Two,
            parity: Parity::Odd,
        };
        assert_eq!(o82.lcr(), Lcr(0x0f));
        assert_eq!(LineSettings::EIGHT_N1.frame_bits(), 10);
        assert_eq!(e71.frame_bits(), 10);
        assert_eq!(o82.frame_bits(), 12);
        assert_eq!(LineSettings::EIGHT_N1.frame_time_ns(115_200), 86_805);
        assert_eq!(LineSettings::EIGHT_N1.frame_time_ns(0), 0);
        assert_eq!(DataBits::from_wlen(7), DataBits::Eight);
    }

    fn any_settings() -> impl Strategy<Value = LineSettings> {
        (0u8..4, any::<bool>(), 0u8..5).prop_map(|(w, s, p)| LineSettings {
            data_bits: DataBits::from_wlen(w),
            stop_bits: if s { StopBits::Two } else { StopBits::One },
            parity: match p {
                0 => Parity::None,
                1 => Parity::Odd,
                2 => Parity::Even,
                3 => Parity::Mark,
                _ => Parity::Space,
            },
        })
    }

    proptest! {
        #[test]
        fn lcr_roundtrip(s in any_settings(), extra in 0u8..4) {
            let lcr = s.lcr();
            prop_assert_eq!(lcr.0 & 0xc0, 0);
            // DLAB/SBC do not disturb decoding.
            let with = Lcr(lcr.0 | (extra << 6));
            prop_assert_eq!(LineSettings::from_lcr(with), s);
        }
    }
}
