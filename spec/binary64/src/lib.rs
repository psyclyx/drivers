//! IEEE 754 binary64 interchange fields for kernels without a floating-point
//! context. Conversions use a rational intermediate, including halfway cases.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#[cfg(kani)]
mod proofs;
const SIGN: u64 = 1 << 63;
const HIDDEN: u64 = 1 << 52;

/// A wire value. Equality preserves signed zeros and NaN payload bits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct Binary64(u64);

impl Binary64 {
    /// Preserve every bit, including infinities and NaNs.
    pub const fn from_bits(bits: u64) -> Self {
        Self(bits)
    }
    /// Integer representation before applying wire byte order.
    pub const fn to_bits(self) -> u64 {
        self.0
    }
    /// Signed or unsigned zero.
    pub const fn is_zero(self) -> bool {
        self.0 & !SIGN == 0
    }
    /// Set for negative encodings, including negative zero.
    pub const fn sign_bit(self) -> bool {
        self.0 & SIGN != 0
    }
    /// Finite value including subnormal encodings.
    pub const fn is_finite(self) -> bool {
        self.exponent() != 2047
    }
    /// Quiet or signaling NaN.
    pub const fn is_nan(self) -> bool {
        !self.is_finite() && self.0 & (HIDDEN - 1) != 0
    }
    const fn exponent(self) -> u32 {
        ((self.0 & !SIGN) >> 52) as u32
    }

    /// Multiply by `units` and round once to nearest with ties to even.
    /// Reject non-finite values, zero scale and overflow.
    pub fn scaled(self, units: u32) -> Option<i64> {
        if units == 0 {
            return None;
        }
        let e = self.exponent();
        // Below 2^-33 even the largest scale cannot reach one half.
        // Above 2^63 no nonzero scale can fit. The intermediate product
        // needs at most 53+32 bits with up to 11 further bits of left shift.
        let m = u128::from(HIDDEN | (self.0 & (HIDDEN - 1))) * u128::from(units);
        let magnitude = match e {
            0..=989 => 0,
            990..=1074 => nearest(m, 1u128 << (1075 - e)),
            1075..=1086 => m << (e - 1075),
            _ => return None,
        };
        let value = magnitude.cast_signed();
        i64::try_from(if self.sign_bit() { -value } else { value }).ok()
    }

    /// Encode `value / units`, rounding once to nearest with ties to even.
    /// Reject a zero denominator. A zero numerator always encodes +0.
    pub fn from_scaled(value: i64, units: u32) -> Option<Self> {
        if units == 0 {
            return None;
        }
        if value == 0 {
            return Some(Self(0));
        }
        let sign = if value < 0 { SIGN } else { 0 };
        let n = u128::from(value.unsigned_abs());
        let d = u128::from(units);
        // Compare the normalized leading bits to find the actual exponent.
        let mut e = 1023 + d.leading_zeros() - n.leading_zeros();
        let below = if e >= 1023 {
            n < d << (e - 1023)
        } else {
            n << (1023 - e) < d
        };
        e -= u32::from(below);
        // The ratio lies in (2^-32,2^63]. Normalize for a 53-bit significand.
        // Both numerator and denominator now fit in at most 85 bits.
        let m = if e <= 1075 {
            nearest(n << (1075 - e), d)
        } else {
            nearest(n, d << (e - 1075))
        };
        // Addition includes the hidden bit and propagates a rounding carry.
        Some(Self(sign | ((u64::from(e - 1) << 52) + m as u64)))
    }
}
fn nearest(n: u128, d: u128) -> u128 {
    let q = n / d;
    let r = n % d;
    q + u128::from(r > d - r || (r == d - r && q & 1 != 0))
}
