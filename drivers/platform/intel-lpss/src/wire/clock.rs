//! The fractional clock divider of the LPSS private block, as Linux's
//! clock framework programs it: `rational_best_approximation`
//! (`lib/math/rational.c`), `clk_fractional_divider_general_approximation`
//! with `CLK_FRAC_DIVIDER_POWER_OF_TWO_PS`, `clk_fd_determine_rate`,
//! `clk_fd_set_rate` and `clk_fd_recalc_rate`
//! (`drivers/clk/clk-fractional-divider.c`).

use core::ops::ControlFlow;

use crate::regs::ClockParams;

/// `mwidth`/`nwidth` of the LPSS divider.
pub const FD_WIDTH: u32 = 15;
/// The largest M and N (`GENMASK(width - 1, 0)`; the divider is not
/// zero-based).
pub const FD_MAX: u32 = (1 << FD_WIDTH) - 1;

/// `rational_best_approximation`: the fraction `n/d` with `n <= max_n`
/// and `d <= max_d` closest to `given_n/given_d`, by continued fractions
/// with the semiconvergent check.
#[must_use]
pub const fn rational_best_approximation(
    given_n: u64,
    given_d: u64,
    max_n: u64,
    max_d: u64,
) -> (u64, u64) {
    let mut at = Expansion::new(given_n, given_d);
    loop {
        match at.step(max_n, max_d) {
            ControlFlow::Continue(next) => at = next,
            ControlFlow::Break(best) => return best,
        }
    }
}

/// A place in the continued fraction of a number: the convergent `n1/d1`,
/// the one before it, and `n/d`, whose expansion continues it.
#[derive(Clone, Copy)]
pub(crate) struct Expansion {
    pub(crate) n: u64,
    pub(crate) d: u64,
    pub(crate) n0: u64,
    pub(crate) d0: u64,
    pub(crate) n1: u64,
    pub(crate) d1: u64,
}

impl Expansion {
    pub(crate) const fn new(n: u64, d: u64) -> Self {
        Self {
            n,
            d,
            n0: 0,
            d0: 1,
            n1: 1,
            d1: 0,
        }
    }

    /// Go to the next convergent, or stop at the best fraction within the
    /// limits. `d` gets smaller with every step, down to 0 where it stops.
    pub(crate) const fn step(self, max_n: u64, max_d: u64) -> ControlFlow<(u64, u64), Self> {
        let Self {
            n,
            d,
            n0,
            d0,
            n1,
            d1,
        } = self;
        if d == 0 {
            return ControlFlow::Break((n1, d1));
        }
        let a = n / d;
        let rest = n % d;
        let n2 = n0.saturating_add(a.saturating_mul(n1));
        let d2 = d0.saturating_add(a.saturating_mul(d1));
        if n2 <= max_n && d2 <= max_d {
            return ControlFlow::Continue(Self {
                n: d,
                d: rest,
                n0: n1,
                d0: d1,
                n1: n2,
                d1: d2,
            });
        }
        let mut t = match (max_d - d0).checked_div(d1) {
            Some(t) => t,
            None => u64::MAX,
        };
        if let Some(tn) = (max_n - n0).checked_div(n1)
            && tn < t
        {
            t = tn;
        }
        // linux: "This tests if the semi-convergent is closer than the
        // previous convergent. If d1 is zero there is no previous
        // convergent as this is the 1st iteration, so always choose the
        // semi-convergent."
        if d1 == 0
            || 2u64.saturating_mul(t) > a
            || (2u64.saturating_mul(t) == a && d0.saturating_mul(d) > d1.saturating_mul(rest))
        {
            return ControlFlow::Break((n0 + t * n1, d0 + t * d1));
        }
        ControlFlow::Break((n1, d1))
    }
}

/// `fls_long(x)`: the 1-based position of the highest set bit, 0 for 0.
#[must_use]
pub const fn fls(x: u64) -> u32 {
    64 - x.leading_zeros()
}

/// M and N of the divider.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Divider {
    /// The numerator.
    pub m: u32,
    /// The denominator.
    pub n: u32,
}

impl Divider {
    /// Read M and N from the register.
    #[must_use]
    pub fn decode(v: ClockParams) -> Self {
        Self {
            m: v.get(ClockParams::M_VAL),
            n: v.get(ClockParams::N_VAL),
        }
    }
    /// `clk_fd_set_rate`'s write: `cur` with M and N replaced, the gate
    /// bits kept.
    #[must_use]
    pub fn apply(self, cur: ClockParams) -> ClockParams {
        cur.with(ClockParams::M_VAL, self.m)
            .with(ClockParams::N_VAL, self.n)
    }
    /// `clk_fd_recalc_rate`: the output for an input of `parent` Hz (the
    /// input itself when M or N is 0).
    #[must_use]
    pub const fn rate(self, parent: u64) -> u64 {
        if self.m == 0 || self.n == 0 {
            parent
        } else {
            parent * self.m as u64 / self.n as u64
        }
    }
}

/// `clk_fractional_divider_general_approximation` with
/// `CLK_FRAC_DIVIDER_POWER_OF_TWO_PS`: when `parent / rate` is too big for
/// N, the rate is scaled up by the power of two the consumer's own
/// prescaler divides by, then approximated.
#[must_use]
pub const fn general_approximation(rate: u64, parent: u64) -> Divider {
    let mut rate = rate;
    if let Some(q) = parent.checked_div(rate) {
        let scale = fls(q.saturating_sub(1));
        if scale > FD_WIDTH {
            rate <<= scale - FD_WIDTH;
        }
    }
    let (m, n) = rational_best_approximation(rate, parent, FD_MAX as u64, FD_MAX as u64);
    Divider {
        m: m as u32,
        n: n as u32,
    }
}

/// The divider `clk_set_rate(rate)` programs on an LPSS function clocked
/// at `parent` Hz, and the rate the clock then runs at:
/// `clk_fd_determine_rate` (a zero rate or one at or above the input
/// passes the input through, as the divider cannot raise its parent's
/// rate) followed by `clk_fd_set_rate`'s own approximation of the
/// determined rate.
#[must_use]
pub const fn set_rate(rate: u64, parent: u64) -> (Divider, u64) {
    let target = if rate == 0 || rate >= parent {
        parent
    } else {
        general_approximation(rate, parent).rate(parent)
    };
    let (m, n) = rational_best_approximation(target, parent, FD_MAX as u64, FD_MAX as u64);
    let d = Divider {
        m: m as u32,
        n: n as u32,
    };
    (d, d.rate(parent))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_approximations() {
        assert_eq!(
            rational_best_approximation(1, 1, FD_MAX as u64, FD_MAX as u64),
            (1, 1)
        );
        assert_eq!(rational_best_approximation(3, 9, 100, 100), (1, 3));
        // pi to 355/113 with room for it.
        assert_eq!(
            rational_best_approximation(3_141_592_653, 1_000_000_000, 400, 400),
            (355, 113)
        );
        // 120 MHz -> 1.8432 MHz (16 x 115200 baud): exactly 48/3125.
        let (d, rate) = set_rate(1_843_200, 120_000_000);
        assert_eq!((d.m, d.n), (48, 3125));
        assert_eq!(rate, 1_843_200);
        // Above the parent: pass through.
        assert_eq!(
            set_rate(200_000_000, 100_000_000),
            (Divider { m: 1, n: 1 }, 100_000_000)
        );
        assert_eq!(set_rate(100_000_000, 100_000_000).1, 100_000_000);
        // A rate so low N would overflow: scaled by the power of two.
        let (d, rate) = set_rate(1_000, 100_000_000);
        assert!(d.m <= FD_MAX && d.n <= FD_MAX && d.n > 0);
        // 100 MHz / 1 kHz needs 17 bits of N: scaled by 4 for the
        // consumer's prescaler.
        assert_eq!((d.m, d.n, rate), (1, 25_000, 4_000));
    }

    #[test]
    fn register_layout() {
        let v = Divider {
            m: 0x7fff,
            n: 0x1234,
        }
        .apply(ClockParams(0x8000_0001));
        assert_eq!(v.0, 0x8000_0001 | 0x7fff << 1 | 0x1234 << 16);
        assert_eq!(
            Divider::decode(v),
            Divider {
                m: 0x7fff,
                n: 0x1234
            }
        );
        assert_eq!(Divider { m: 0, n: 5 }.rate(7), 7);
    }
}
