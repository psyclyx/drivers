//! IEEE 754 binary32 fields for kernels without a floating-point context.
//!
//! [`Binary32`] preserves every bit of the wire value. Conversions to
//! and from scaled integers round the exact fraction to nearest with ties
//! to even. For example, use 1,000,000 units per one for micro-units.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#[cfg(kani)]
mod proofs;

const SIGN: u32 = 1 << 31;
const HIDDEN: u32 = 1 << 23;

/// One IEEE 754 binary32 interchange field. Equality compares raw bits,
/// distinguishing NaN payloads and both spellings of zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct Binary32(u32);

impl Binary32 {
    /// Preserve the raw encoding, including non-finite values.
    pub const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }
    /// Raw bits for a register or protocol field.
    pub const fn to_bits(self) -> u32 {
        self.0
    }

    /// True for either signed zero.
    pub const fn is_zero(self) -> bool {
        self.0 & !SIGN == 0
    }
    /// Value of the sign bit, even on a zero or NaN.
    pub const fn sign_bit(self) -> bool {
        self.0 & SIGN != 0
    }
    /// True for a finite positive or negative value, including zero and subnormals.
    pub const fn is_finite(self) -> bool {
        self.exponent() != 255
    }
    /// True when the encoding is a quiet or signaling NaN.
    pub const fn is_nan(self) -> bool {
        self.exponent() == 255 && (self.0 & (HIDDEN - 1)) != 0
    }
    const fn exponent(self) -> u32 {
        (self.0 & !SIGN) >> 23
    }

    /// Multiply by `units` and round the result to a signed integer.
    /// Returns `None` for zero scale, overflow, infinity or NaN.
    pub fn scaled(self, units: u32) -> Option<i64> {
        if units == 0 {
            return None;
        }
        let exponent = self.exponent();
        // Subnormals and exponents below 94 round to zero even at the
        // largest u32 scale. All exponents above 190 already exceed 2^63.
        let significand = HIDDEN | (self.0 & (HIDDEN - 1));
        let product = u64::from(significand) * u64::from(units);
        let magnitude = match exponent {
            0..=93 => 0,
            94..=149 => nearest(product, 1u64 << (150 - exponent)),
            150..=190 => product.checked_mul(1u64 << (exponent - 150))?,
            _ => return None,
        };
        if self.sign_bit() && magnitude == 1 << 63 {
            return Some(i64::MIN);
        }
        let value = i64::try_from(magnitude).ok()?;
        Some(if self.sign_bit() { -value } else { value })
    }

    /// Encode the exact rational `value / units` rounded once to binary32.
    /// A zero denominator returns `None`. Zero encodes as positive zero.
    pub fn from_scaled(value: i64, units: u32) -> Option<Self> {
        if units == 0 {
            return None;
        }
        if value == 0 {
            return Some(Self(0));
        }
        let sign = if value < 0 { SIGN } else { 0 };
        let n = value.unsigned_abs();
        let d = u64::from(units);
        // The leading bit of n/d lies either at the difference of the
        // leading bit indices or one bit below. Work in biased exponents.
        let mut exp = 127 + d.leading_zeros() - n.leading_zeros();
        let below = if exp >= 127 {
            n < (d << (exp - 127))
        } else {
            (n << (127 - exp)) < d
        };
        exp -= u32::from(below);
        // 2^-32 < n/d <= 2^63. Normalize for a 24-bit significand.
        // A shifted numerator stays below d*2^24, a shifted denominator
        // at most n/2^23. A rounding carry advances the encoded exponent.
        let m = if exp <= 150 {
            nearest(n << (150 - exp), d)
        } else {
            nearest(n, d << (exp - 150))
        };
        Some(Self(sign | (((exp - 1) << 23) + m as u32)))
    }
}

fn nearest(n: u64, d: u64) -> u64 {
    let q = n / d;
    let r = n % d;
    let complement = d - r;
    q + u64::from(r > complement || (r == complement && q & 1 != 0))
}
