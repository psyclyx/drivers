//! Interpret the 44-word AV1 film grain report. See
//! mfc_core_get_av1_film_grain_info in mfc_core_reg_api.c.
//! Coefficients retain the encoded +128 bias.

use crate::{Fault, Result};

/// Point positions and corresponding scaling table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Curve<const N: usize> {
    count: u8,
    /// Intensity values. The first [`Self::count`] elements are valid.
    pub position: [u8; N],
    /// Scaling factors in intensity order.
    pub scale: [u8; N],
}

fn bytes<const N: usize>(w: &[u32; 44], start: usize) -> [u8; N] {
    core::array::from_fn(|i| {
        let j = start + i;
        (w[j / 4] >> (8 * (j % 4))) as u8
    })
}

impl<const N: usize> Curve<N> {
    fn unpack(w: &[u32; 44], pos: usize, scale: usize) -> Self {
        Self {
            count: (w[pos] & 15) as u8,
            position: bytes(w, pos * 4 + 1),
            scale: bytes(w, scale * 4),
        }
    }
    const fn fits(&self) -> bool {
        self.count() <= N
    }
    /// Number of reported points.
    pub const fn count(&self) -> usize {
        self.count as usize
    }
    /// Iterate only over active position and scaling pairs.
    pub fn points(&self) -> impl Iterator<Item = (u8, u8)> + '_ {
        self.position
            .iter()
            .copied()
            .zip(self.scale.iter().copied())
            .take(self.count())
    }
}

/// One of two chrominance component records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chroma {
    /// Scaling points.
    pub curve: Curve<10>,
    /// Encoded autoregressive coefficients.
    pub coefficients: [u8; 25],
    /// Chrominance multiplier.
    pub mult: u8,
    /// Luminance multiplier.
    pub luma_mult: u8,
    /// Nine-bit offset.
    pub offset: u16,
}

impl Chroma {
    fn unpack(w: &[u32; 44], start: usize, coeff: usize, last: u32) -> Self {
        Self {
            curve: Curve::unpack(w, start, start + 3),
            coefficients: bytes(w, coeff * 4),
            mult: last as u8,
            luma_mult: (last >> 8) as u8,
            offset: ((last >> 16) & 511) as u16,
        }
    }
}

/// AV1 grain synthesis metadata for one decoded picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FilmGrain {
    /// Apply synthesis to this picture.
    pub apply: bool,
    /// Grain generator seed.
    pub seed: u16,
    /// Luminance scaling points.
    pub luma: Curve<14>,
    /// Luminance autoregressive coefficients in +128 coding.
    pub coefficients: [u8; 24],
    /// Blue component.
    pub cb: Chroma,
    /// Red component.
    pub cr: Chroma,
    /// Use the luma curve for chroma.
    pub from_luma: bool,
    /// Grain scaling exponent, with the bias of eight added.
    pub scaling: u8,
    /// Autoregression coefficient lag.
    pub lag: u8,
    /// Autoregression shift, with the bias of six added.
    pub shift: u8,
    /// Additional grain scale shift.
    pub scale_shift: u8,
    /// Overlap grain blocks.
    pub overlap: bool,
    /// Clip to restricted range.
    pub restricted: bool,
    /// Matrix coefficients identify RGB.
    pub identity: bool,
}
impl FilmGrain {
    /// Unpack dwords and check each firmware-supplied point count.
    pub fn decode(w: &[u32; 44]) -> Result<Self> {
        let f = Self {
            apply: w[0] & 1 != 0,
            seed: (w[0] >> 1) as u16,
            luma: Curve::unpack(w, 1, 5),
            coefficients: bytes(w, 22 * 4),
            cb: Chroma::unpack(w, 9, 28, w[42] >> 4),
            cr: Chroma::unpack(w, 15, 35, w[43]),
            from_luma: w[8] & (1 << 16) != 0,
            scaling: 8 + (w[21] & 3) as u8,
            lag: ((w[21] >> 2) & 3) as u8,
            shift: 6 + (w[42] & 3) as u8,
            scale_shift: ((w[42] >> 2) & 3) as u8,
            overlap: w[43] & (1 << 25) != 0,
            restricted: w[43] & (1 << 26) != 0,
            identity: w[43] & (1 << 27) != 0,
        };
        if f.luma.fits() && f.cb.curve.fits() && f.cr.curve.fits() {
            Ok(f)
        } else {
            Err(Fault::Metadata.into())
        }
    }
}
