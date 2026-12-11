//! The line-control word (`UART011_LCRH`) as `pl011_set_termios` builds it
//! from `termios.c_cflag`.

use crate::regs::LcrH;

/// Word length (`CSIZE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DataBits {
    /// `CS5` (`UART01x_LCRH_WLEN_5`).
    Five,
    /// `CS6`.
    Six,
    /// `CS7`.
    Seven,
    /// `CS8`.
    Eight,
}

impl DataBits {
    /// The `WLEN` field value.
    #[must_use]
    pub const fn wlen(self) -> u32 {
        match self {
            DataBits::Five => 0,
            DataBits::Six => 1,
            DataBits::Seven => 2,
            DataBits::Eight => 3,
        }
    }
    /// From a `WLEN` field value.
    #[must_use]
    pub const fn from_wlen(v: u32) -> Self {
        match v & 3 {
            0 => DataBits::Five,
            1 => DataBits::Six,
            2 => DataBits::Seven,
            _ => DataBits::Eight,
        }
    }
    /// Bits per character.
    #[must_use]
    pub const fn count(self) -> u32 {
        5 + self.wlen()
    }
}

/// Stop bits (`CSTOPB`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum StopBits {
    /// One.
    One,
    /// Two (`UART01x_LCRH_STP2`).
    Two,
}

/// Parity (`PARENB`, `PARODD`, `CMSPAR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Parity {
    /// None.
    None,
    /// Odd (`PEN`).
    Odd,
    /// Even (`PEN | EPS`).
    Even,
    /// Stick parity, mark: `CMSPAR | PARODD` (`PEN | SPS`).
    Mark,
    /// Stick parity, space: `CMSPAR` without `PARODD` (`PEN | EPS | SPS`).
    Space,
}

/// Everything `pl011_set_termios` folds into `LCRH`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LineControl {
    /// Word length.
    pub data_bits: DataBits,
    /// Stop bits.
    pub stop_bits: StopBits,
    /// Parity.
    pub parity: Parity,
    /// FIFOs enabled (`UART01x_LCRH_FEN`; Linux sets it whenever
    /// `fifosize > 1`).
    pub fifo: bool,
}

impl LineControl {
    /// 8N1 with FIFOs: the console default.
    pub const N8_1: Self = Self {
        data_bits: DataBits::Eight,
        stop_bits: StopBits::One,
        parity: Parity::None,
        fifo: true,
    };

    /// `lcr_h` as `pl011_set_termios` computes it (without `BRK`, which
    /// `pl011_break_ctl` toggles separately).
    #[must_use]
    pub const fn encode(self) -> LcrH {
        let mut v = (self.data_bits.wlen()) << 5;
        if matches!(self.stop_bits, StopBits::Two) {
            v |= 1 << 3;
        }
        match self.parity {
            Parity::None => {}
            Parity::Odd => v |= 1 << 1,
            Parity::Even => v |= (1 << 1) | (1 << 2),
            Parity::Mark => v |= (1 << 1) | (1 << 7),
            Parity::Space => v |= (1 << 1) | (1 << 2) | (1 << 7),
        }
        if self.fifo {
            v |= 1 << 4;
        }
        LcrH(v)
    }

    /// The settings a line-control word describes (`BRK` ignored).
    #[must_use]
    pub const fn decode(lcr_h: LcrH) -> Self {
        let v = lcr_h.0;
        let pen = v & (1 << 1) != 0;
        let eps = v & (1 << 2) != 0;
        let sps = v & (1 << 7) != 0;
        let parity = match (pen, eps, sps) {
            (false, _, _) => Parity::None,
            (true, false, false) => Parity::Odd,
            (true, true, false) => Parity::Even,
            (true, false, true) => Parity::Mark,
            (true, true, true) => Parity::Space,
        };
        Self {
            data_bits: DataBits::from_wlen((v >> 5) & 3),
            stop_bits: if v & (1 << 3) != 0 {
                StopBits::Two
            } else {
                StopBits::One
            },
            parity,
            fifo: v & (1 << 4) != 0,
        }
    }

    /// Bits on the wire per character (`tty_get_frame_size`): start bit,
    /// data, parity, stop bits.
    #[must_use]
    pub const fn frame_bits(self) -> u32 {
        1 + self.data_bits.count()
            + if matches!(self.parity, Parity::None) {
                0
            } else {
                1
            }
            + if matches!(self.stop_bits, StopBits::Two) {
                2
            } else {
                1
            }
    }

    /// Nanoseconds one character takes at `baud` (`rs485_tx_drain_interval`:
    /// `DIV_ROUND_UP(bits * NSEC_PER_SEC, baud)`); zero for a zero baud.
    #[must_use]
    pub const fn char_time_ns(self, baud: u32) -> u64 {
        if baud == 0 {
            return 0;
        }
        (self.frame_bits() as u64 * 1_000_000_000).div_ceil(baud as u64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_values() {
        assert_eq!(LineControl::N8_1.encode(), LcrH(0x70), "WLEN_8 | FEN");
        let e71 = LineControl {
            data_bits: DataBits::Seven,
            stop_bits: StopBits::One,
            parity: Parity::Even,
            fifo: false,
        };
        assert_eq!(e71.encode(), LcrH(0x40 | 0x02 | 0x04));
        assert_eq!(LineControl::decode(LcrH(0x46)), e71);
        assert_eq!(LineControl::N8_1.frame_bits(), 10);
        assert_eq!(e71.frame_bits(), 10);
        assert_eq!(LineControl::N8_1.char_time_ns(115_200), 86_806);
        assert_eq!(LineControl::N8_1.char_time_ns(0), 0);
        assert_eq!(DataBits::Eight.count(), 8);
        assert_eq!(DataBits::from_wlen(7), DataBits::Eight);
        let m = LineControl {
            parity: Parity::Mark,
            stop_bits: StopBits::Two,
            ..LineControl::N8_1
        };
        assert_eq!(m.encode().0, 0x70 | 0x02 | 0x80 | 0x08);
        assert_eq!(LineControl::decode(m.encode()), m);
        assert_eq!(m.frame_bits(), 12);
        // BRK is not part of the settings.
        assert_eq!(LineControl::decode(LcrH(0x71)), LineControl::N8_1);
    }

    fn arb_line() -> impl Strategy<Value = LineControl> {
        (
            prop_oneof![
                Just(DataBits::Five),
                Just(DataBits::Six),
                Just(DataBits::Seven),
                Just(DataBits::Eight)
            ],
            prop_oneof![Just(StopBits::One), Just(StopBits::Two)],
            prop_oneof![
                Just(Parity::None),
                Just(Parity::Odd),
                Just(Parity::Even),
                Just(Parity::Mark),
                Just(Parity::Space)
            ],
            any::<bool>(),
        )
            .prop_map(|(data_bits, stop_bits, parity, fifo)| LineControl {
                data_bits,
                stop_bits,
                parity,
                fifo,
            })
    }

    proptest! {
        #[test]
        fn roundtrip(l in arb_line()) {
            prop_assert_eq!(LineControl::decode(l.encode()), l);
            prop_assert_eq!(l.encode().0 & 1, 0, "never sets BRK");
            prop_assert!((7..=12).contains(&l.frame_bits()));
        }
    }
}
