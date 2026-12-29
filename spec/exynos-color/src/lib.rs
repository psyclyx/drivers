// SPDX-License-Identifier: GPL-2.0-only
//! # halos-exynos-color
//!
//! Shared Samsung image processing tables for the display preprocessor
//! and 2D compositor.
//!
//! ## Layers
//!
//! [Precision] selects one of seven banks. [HORIZONTAL] and [VERTICAL]
//! store the first nine phases. [Curve], [Eotf], [Tone] and [Gamut]
//! describe the high dynamic range signal path in hardware units.
//!
//! ## Who owns what
//!
//! The caller owns color profiles and passes borrowed tables to each
//! engine. The taps are immutable. No register or DMA access occurs here.
//!
//! ## Lifecycle
//!
//! Validate curve bounds with [Curve::fits]. Iterate [pairs] to emit
//! each axis in increasing packed-word order. Use [tap] to encode the
//! signed values of the selected filter.
//!
//! ## Wiring it into a kernel
//!
//! Match the step precision to the consumer. Drivers arbitrate bank
//! sharing and enforce their own stage dependency and field limits.
//!
//! linux: display/samsung/cal_common/exynos_dpp_coef.h and
//! cal_9865/{dpp_reg,hdr_reg}.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod taps;
pub use taps::{HORIZONTAL, VERTICAL};
#[cfg(kani)]
mod proofs;

/// Diagnostic name.
pub const DEVICE: &str = "exynos-color";

/// Fractional bits in a source coordinate increment per output pixel.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Precision {
    /// 16 fractional bits in the 2D scaler.
    Compositor,
    /// 20 fractional bits in the display scaler.
    Display,
}
impl Precision {
    /// Unity increment for this consumer.
    #[inline]
    #[must_use]
    pub const fn one(self) -> u32 {
        match self {
            Self::Compositor => 1 << 16,
            Self::Display => 1 << 20,
        }
    }

    /// Bank from unity or interpolation through six downsample regions.
    /// The strongest filter also handles reductions above four.
    #[inline]
    #[must_use]
    pub const fn filter(self, step: u32) -> usize {
        let eight = self.one() * 8;
        if step <= eight / 8 {
            0
        } else if step <= eight / 7 {
            1
        } else if step <= eight / 6 {
            2
        } else if step <= eight / 5 {
            3
        } else if step <= eight / 4 {
            4
        } else if step <= eight / 3 {
            5
        } else {
            6
        }
    }
}

/// Low eleven two's-complement bits of a scaler tap.
#[inline]
#[must_use]
pub const fn tap(value: i16) -> u32 {
    (value.cast_unsigned() as u32) & 0x7ff
}

/// Pack a pair of even and odd entries with the even index at the low end.
#[inline]
#[must_use]
pub const fn pair(even: u16, odd: u16) -> u32 {
    even as u32 | (odd as u32) << 16
}

/// Increasing pairs, filling an absent final odd entry with zero.
#[inline]
pub fn pairs(values: &[u16]) -> impl ExactSizeIterator<Item = u32> + '_ {
    values
        .chunks(2)
        .map(|v| pair(v[0], v.get(1).copied().unwrap_or(0)))
}

/// A piecewise curve stored as ordered even/odd pairs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Curve<const N: usize> {
    /// Input thresholds.
    pub x: [u16; N],
    /// Corresponding output values.
    pub y: [u16; N],
}
impl<const N: usize> Curve<N> {
    /// Check both axes against the target field widths.
    #[must_use]
    pub fn fits(&self, x: u16, y: u16) -> bool {
        self.x.iter().all(|v| *v <= x) && self.y.iter().all(|v| *v <= y)
    }
}

/// Electrical to linear light transform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Eotf {
    /// Ten-bit inputs to sixteen-bit outputs.
    pub curve: Curve<40>,
    /// Linearization scale.
    pub scaler: u16,
    /// Enable table lookup.
    pub lookup: bool,
}

/// Three-component color correction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gamut {
    /// Three rows of signed coefficients.
    pub coefficients: [i16; 9],
    /// Signed fourteen-bit offsets.
    pub offsets: [i16; 3],
}

/// Tone mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tone {
    /// Twelve-bit luma coefficients.
    pub luma: [u16; 3],
    /// Threshold, base, slope and delta.
    pub mix: [u16; 4],
    /// Thirteen-bit transfer points.
    pub curve: Curve<48>,
}
