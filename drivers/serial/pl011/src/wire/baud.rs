//! Baud-rate divisor arithmetic from `pl011_set_termios`.
//!
//! The PL011 divides `uartclk` by `16 × (IBRD + FBRD/64)` (or by 8 with
//! the ST oversampling bit). Linux computes the combined 22-bit quotient
//! `quot = round(uartclk × 4 / baud)` (`× 8` for oversampled rates above
//! `uartclk / 16`) and splits it: `FBRD = quot & 0x3f`, `IBRD = quot >> 6`.

use crate::error::Invalid;

/// The two divisor registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Divisor {
    /// `IBRD`, 16 bits.
    pub ibrd: u16,
    /// `FBRD`, 6 bits.
    pub fbrd: u8,
}

impl Divisor {
    /// Largest `IBRD`.
    pub const IBRD_MAX: u32 = 0xffff;
    /// `FBRD` width.
    pub const FBRD_BITS: u32 = 6;

    /// Split a combined quotient (`pl011_set_termios`: `quot & 0x3f`,
    /// `quot >> 6`). `None` if `IBRD` would not fit.
    #[must_use]
    pub const fn from_quot(quot: u32) -> Option<Self> {
        let ibrd = quot >> Self::FBRD_BITS;
        if ibrd > Self::IBRD_MAX {
            return None;
        }
        Some(Self {
            ibrd: ibrd as u16,
            fbrd: (quot & 0x3f) as u8,
        })
    }
    /// The combined quotient.
    #[must_use]
    pub const fn to_quot(self) -> u32 {
        ((self.ibrd as u32) << Self::FBRD_BITS) | (self.fbrd as u32 & 0x3f)
    }
    /// The divisor for `baud` at `uartclk` (`oversampling`: an ST part
    /// whose `OVSFACT` allows `baud > uartclk / 16`). Fails for a zero
    /// baud, a baud above [`max_baud`], or one so low `IBRD` overflows.
    pub const fn for_baud(uartclk: u32, baud: u32, oversampling: bool) -> Result<Self, Invalid> {
        if baud == 0 || uartclk == 0 {
            return Err(Invalid::Baud { baud, uartclk });
        }
        if baud > max_baud(uartclk, oversampling) {
            return Err(Invalid::Baud { baud, uartclk });
        }
        let q = quot_for(uartclk, baud, oversampling);
        if q == 0 {
            return Err(Invalid::Baud { baud, uartclk });
        }
        match Self::from_quot(q) {
            Some(d) => Ok(d),
            None => Err(Invalid::Baud { baud, uartclk }),
        }
    }
}

/// `clkdiv`: 8 with ST oversampling, else 16.
#[must_use]
pub const fn clkdiv(oversampling: bool) -> u32 {
    if oversampling { 8 } else { 16 }
}

/// `max_baud = port->uartclk / clkdiv`.
#[must_use]
pub const fn max_baud(uartclk: u32, oversampling: bool) -> u32 {
    uartclk / clkdiv(oversampling)
}

/// `DIV_ROUND_CLOSEST` for unsigned operands; `d == 0` yields zero.
#[must_use]
const fn div_round_closest(n: u64, d: u64) -> u64 {
    match (n + d / 2).checked_div(d) {
        Some(q) => q,
        None => 0,
    }
}

/// The combined quotient `pl011_set_termios` computes, including the ST
/// oversampling adjustment for 3 Mbaud and above ("to avoid delayed
/// sampling of start bit at high speeds"). Zero for a zero baud.
#[must_use]
pub const fn quot_for(uartclk: u32, baud: u32, oversampling: bool) -> u32 {
    if baud == 0 {
        return 0;
    }
    let mut quot = if baud > uartclk / 16 {
        div_round_closest(uartclk as u64 * 8, baud as u64)
    } else {
        div_round_closest(uartclk as u64 * 4, baud as u64)
    };
    if oversampling {
        if baud >= 3_000_000 && baud < 3_250_000 && quot > 1 {
            quot -= 1;
        } else if baud > 3_250_000 && quot > 2 {
            quot -= 2;
        }
    }
    if quot > u32::MAX as u64 {
        u32::MAX
    } else {
        quot as u32
    }
}

/// The rate a divisor actually produces: `uartclk × 4 / quot`
/// (`× 8` when `OVSFACT` is set). Zero for a zero quotient.
#[must_use]
pub const fn actual_baud(uartclk: u32, quot: u32, ovsfact: bool) -> u32 {
    if quot == 0 {
        return 0;
    }
    let num = uartclk as u64 * if ovsfact { 8 } else { 4 };
    let b = div_round_closest(num, quot as u64);
    if b > u32::MAX as u64 {
        u32::MAX
    } else {
        b as u32
    }
}

/// Does `baud` need the ST `OVSFACT` bit (`baud > uartclk / 16`)?
#[must_use]
pub const fn needs_ovsfact(uartclk: u32, baud: u32) -> bool {
    baud > uartclk / 16
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        // QEMU virt: 24 MHz, 115200 -> quot 833 -> IBRD 13, FBRD 1.
        let d = Divisor::for_baud(24_000_000, 115_200, false).unwrap();
        assert_eq!(d, Divisor { ibrd: 13, fbrd: 1 });
        assert_eq!(d.to_quot(), 833);
        assert_eq!(actual_baud(24_000_000, 833, false), 115_246);
        // The PL011 TRM's example: 4 MHz, 230400 -> 1.085 -> IBRD 1, FBRD 5 (0.0825*64 = 5.44 -> ... quot = round(16e6/230400)= 69 -> 1,5).
        let d = Divisor::for_baud(4_000_000, 230_400, false).unwrap();
        assert_eq!(d, Divisor { ibrd: 1, fbrd: 5 });
        assert_eq!(max_baud(24_000_000, false), 1_500_000);
        assert_eq!(max_baud(24_000_000, true), 3_000_000);
        assert!(Divisor::for_baud(24_000_000, 2_000_000, false).is_err());
        assert!(Divisor::for_baud(24_000_000, 0, false).is_err());
        assert!(Divisor::for_baud(0, 9600, false).is_err());
        // Too slow: IBRD overflows (24 MHz / 16 / 65535 = 22.9 baud).
        assert!(Divisor::for_baud(24_000_000, 20, false).is_err());
        assert!(Divisor::for_baud(24_000_000, 23, false).is_ok());
        // ST oversampling: 48 MHz, 3.0 Mbaud is exactly uartclk/16 -> quot 4*48e6/3e6 = 64, minus 1.
        assert_eq!(quot_for(48_000_000, 3_000_000, true), 63);
        assert_eq!(quot_for(48_000_000, 3_500_000, true), 110 - 2);
        assert!(needs_ovsfact(48_000_000, 3_500_000));
        assert!(!needs_ovsfact(48_000_000, 115_200));
        assert_eq!(quot_for(48_000_000, 0, true), 0);
        assert_eq!(actual_baud(1, 0, false), 0);
        assert_eq!(Divisor::from_quot(0x40_0000), None);
        assert_eq!(
            Divisor::from_quot(0x3f_ffff),
            Some(Divisor {
                ibrd: 0xffff,
                fbrd: 63
            })
        );
        assert_eq!(clkdiv(true), 8);
    }

    proptest! {
        /// Splitting and recombining the quotient is the identity, and the
        /// produced rate is within half a quotient step of the request.
        #[test]
        fn divisor_roundtrip_and_accuracy(uartclk in 1_000_000u32..200_000_000, baud in 300u32..4_000_000) {
            let ovs = false;
            match Divisor::for_baud(uartclk, baud, ovs) {
                Ok(d) => {
                    let q = d.to_quot();
                    prop_assert_eq!(Divisor::from_quot(q), Some(d));
                    prop_assert_eq!(q, quot_for(uartclk, baud, ovs));
                    // actual = round(4*clk/q), q = round(4*clk/baud): relative error <= 1/(2q-1),
                    // plus half a unit from rounding the reported rate.
                    let actual = f64::from(actual_baud(uartclk, q, ovs));
                    let err = (actual - f64::from(baud)).abs() / f64::from(baud);
                    prop_assert!(err <= 1.0 / (2.0 * f64::from(q) - 1.0) + 0.5 / f64::from(baud) + 1e-9, "err {err} q {q}");
                }
                Err(_) => {
                    prop_assert!(baud > max_baud(uartclk, ovs) || quot_for(uartclk, baud, ovs) >> 6 > 0xffff);
                }
            }
        }
    }
}
