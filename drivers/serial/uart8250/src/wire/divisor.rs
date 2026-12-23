//! Baud rate ↔ divisor latch.
//!
//! The 8250 divides its reference clock by `16 × DL` to make the bit
//! clock, so `baud = uartclk / (16 × quot)` and Linux picks
//! `quot = DIV_ROUND_CLOSEST(uartclk, 16 × baud)` (`uart_get_divisor`,
//! `drivers/tty/serial/serial_core.c`). Two chip-specific rules sit on
//! top in `serial8250_do_get_divisor()` (`8250_port.c`): the SMSC Super
//! I/O "magic multiplier" divisors `0x8001`/`0x8002` for rates above
//! `uartclk / 16`, and the Oxford 952 rev B `UART_BUG_QUOT` workaround
//! that never leaves the low byte zero.

use crate::regs::UART_DIV_MAX;

/// A divisor latch value with the rate it will produce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Divisor {
    /// The 16-bit value for `DLM:DLL`.
    pub quot: u16,
    /// `uartclk / (16 × quot)`, the rate the line will actually run at
    /// (for a magic divisor, the rate SMSC documents).
    pub actual: u32,
}

/// The baud rates a port can produce: `serial8250_get_baud_rate()`'s
/// `min..=max`, where `max` allows 1 % so a marginally slow clock still
/// matches a standard rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BaudRange {
    /// `uartclk / 16 / UART_DIV_MAX` (halved with the magic multiplier).
    pub min: u32,
    /// `(uartclk + uartclk / 100) / 16` (`/ 4` with the magic multiplier).
    pub max: u32,
}

impl BaudRange {
    /// Is `baud` producible?
    #[inline]
    #[must_use]
    pub const fn contains(&self, baud: u32) -> bool {
        baud >= self.min && baud <= self.max
    }
}

/// `serial8250_get_baud_rate()`'s bounds for `uartclk`.
#[must_use]
pub const fn baud_range(uartclk: u32, magic_multiplier: bool) -> BaudRange {
    let tolerance = uartclk / 100;
    if magic_multiplier {
        BaudRange {
            min: (uartclk / 16 / UART_DIV_MAX) >> 1,
            max: (uartclk + tolerance) / 4,
        }
    } else {
        BaudRange {
            min: uartclk / 16 / UART_DIV_MAX,
            max: (uartclk + tolerance) / 16,
        }
    }
}

/// `DIV_ROUND_CLOSEST(uartclk, 16 * baud)`: `uart_get_divisor()` without
/// the `UPF_SPD_CUST` custom-divisor path (the caller passes a divisor
/// directly with [`rate_of`] if it wants one).
#[must_use]
pub const fn uart_get_divisor(uartclk: u32, baud: u32) -> u32 {
    let d = 16 * baud as u64;
    if d == 0 {
        return 0;
    }
    ((uartclk as u64 + d / 2) / d) as u32
}

/// `serial8250_do_get_divisor()`: the latch value for `baud`, with the
/// SMSC magic divisors when `magic_multiplier` (`UPF_MAGIC_MULTIPLIER`)
/// and the Oxford 952 rev B fix when `bug_quot` (`UART_BUG_QUOT`).
///
/// Returns `None` when the rate is outside [`baud_range`] (Linux clamps
/// through `uart_get_baud_rate()` instead; a pure function reports) or
/// when the divisor would not fit the 16-bit latch.
#[must_use]
pub const fn divisor_for(
    uartclk: u32,
    baud: u32,
    magic_multiplier: bool,
    bug_quot: bool,
) -> Option<Divisor> {
    if uartclk == 0 || baud == 0 || !baud_range(uartclk, magic_multiplier).contains(baud) {
        return None;
    }
    let quot = if magic_multiplier && baud >= uartclk / 6 {
        0x8001
    } else if magic_multiplier && baud >= uartclk / 12 {
        0x8002
    } else {
        uart_get_divisor(uartclk, baud)
    };
    let Some(quot) = latch(quot, bug_quot) else {
        return None;
    };
    Some(Divisor {
        quot,
        actual: rate_of(uartclk, quot, magic_multiplier),
    })
}

/// The latch value for a divisor, with `UART_BUG_QUOT`'s fix, or `None` if
/// there is none.
pub(crate) const fn latch(mut quot: u32, bug_quot: bool) -> Option<u16> {
    if bug_quot && quot.trailing_zeros() >= 8 {
        quot += 1;
    }
    if quot == 0 || quot > UART_DIV_MAX {
        return None;
    }
    Some(quot as u16)
}

/// The rate a latch value produces: `uartclk / (16 × quot)`, or for the
/// SMSC magic divisors (bit 15 set with the multiplier enabled) the
/// prescaler-bypassed `uartclk / 4 / (quot & 0x7fff)`
/// (`serial8250_do_get_divisor()`'s comment). Zero for a zero divisor.
#[must_use]
pub const fn rate_of(uartclk: u32, quot: u16, magic_multiplier: bool) -> u32 {
    if quot == 0 {
        return 0;
    }
    if magic_multiplier && quot & 0x8000 != 0 {
        let q = (quot & 0x7fff) as u32;
        if q == 0 {
            return 0;
        }
        return uartclk / 4 / q;
    }
    uartclk / (16 * quot as u32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const CLK: u32 = 1_843_200;

    #[test]
    fn pc_rates() {
        assert_eq!(divisor_for(CLK, 115_200, false, false).unwrap().quot, 1);
        assert_eq!(divisor_for(CLK, 9600, false, false).unwrap().quot, 12);
        assert_eq!(divisor_for(CLK, 300, false, false).unwrap().quot, 384);
        assert_eq!(divisor_for(CLK, 50, false, false).unwrap().quot, 2304);
        assert_eq!(
            divisor_for(CLK, 115_200, false, false).unwrap().actual,
            115_200
        );
        // 1% tolerance: 116352 is still accepted, 117000 is not.
        assert!(divisor_for(CLK, 116_352, false, false).is_some());
        assert!(divisor_for(CLK, 117_000, false, false).is_none());
        assert!(divisor_for(CLK, 0, false, false).is_none());
        assert!(divisor_for(0, 9600, false, false).is_none());
        assert_eq!(
            baud_range(CLK, false),
            BaudRange {
                min: 1,
                max: 116_352
            }
        );
    }

    #[test]
    fn magic_multiplier_and_bug_quot() {
        let r = baud_range(CLK, true);
        assert_eq!(r.max, (CLK + CLK / 100) / 4);
        assert_eq!(divisor_for(CLK, 460_800, true, false).unwrap().quot, 0x8001);
        assert_eq!(divisor_for(CLK, 230_400, true, false).unwrap().quot, 0x8002);
        assert_eq!(divisor_for(CLK, 115_200, true, false).unwrap().quot, 1);
        assert_eq!(rate_of(CLK, 0x8001, true), 460_800);
        assert_eq!(rate_of(CLK, 0x8002, true), 230_400);
        assert_eq!(rate_of(CLK, 0x8000, true), 0);
        assert_eq!(rate_of(CLK, 0, false), 0);
        // 1843200 / 16 / 256 = 450 baud needs quot 256: low byte zero.
        assert_eq!(divisor_for(CLK, 450, false, false).unwrap().quot, 256);
        assert_eq!(divisor_for(CLK, 450, false, true).unwrap().quot, 257);
    }

    proptest! {
        #[test]
        fn divisor_is_round_closest(uartclk in 1u32..=200_000_000, baud in 1u32..=10_000_000) {
            let q = u64::from(uart_get_divisor(uartclk, baud));
            let d = 16 * u64::from(baud);
            let c = u64::from(uartclk);
            // The closest integer to c / d: |q*d - c| <= d/2.
            prop_assert!(q * d <= c + d / 2 && c <= q * d + d / 2, "{q} {c} {d}");
        }

        #[test]
        fn divisor_for_is_in_range_and_close(uartclk in 1_000u32..=200_000_000, baud in 1u32..=50_000_000) {
            match divisor_for(uartclk, baud, false, false) {
                Some(d) => {
                    prop_assert!(baud_range(uartclk, false).contains(baud));
                    prop_assert!(d.quot >= 1);
                    // The produced rate is within one divisor step of the request.
                    let hi = uartclk / (16 * u32::from(d.quot));
                    let lo = uartclk / (16 * (u32::from(d.quot) + 1));
                    prop_assert!(baud + baud / 100 + 1 >= lo && baud <= hi + hi / 2 + 1, "{baud} {d:?} {lo} {hi}");
                    prop_assert_eq!(d.actual, rate_of(uartclk, d.quot, false));
                }
                None => prop_assert!(!baud_range(uartclk, false).contains(baud) || uart_get_divisor(uartclk, baud) > UART_DIV_MAX || uart_get_divisor(uartclk, baud) == 0),
            }
        }

        #[test]
        fn bug_quot_never_leaves_low_byte_zero(uartclk in 1_000u32..=200_000_000, baud in 1u32..=50_000_000) {
            if let Some(d) = divisor_for(uartclk, baud, false, true) {
                prop_assert_ne!(d.quot & 0xff, 0);
            }
        }
    }
}
