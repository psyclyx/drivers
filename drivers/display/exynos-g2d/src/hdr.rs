//! HDR10+ coefficients in the two G2D layouts.
//! linux: g2d_debug.c HDR10P_INFO_*. See also AOSP's
//! GS101, GS201 and Zuma libacryl_hdr_plugin.cpp.
use crate::{Family, Invalid, Result, Unsupported};
pub use exynos_color::{Curve, Eotf, Gamut, Tone};
use exynos_color::{pair, pairs};

/// Gamut control in the original HDR bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LegacyGamut {
    /// Signed nineteen-bit row-major matrix.
    pub coefficients: [i32; 9],
    /// Signed seventeen-bit offsets.
    pub offsets: [i32; 3],
}
/// Tone mapping in the original HDR bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LegacyTone {
    /// Ten-bit RGB coefficients.
    pub luma: [u16; 3],
    /// Sixteen-bit minimum and maximum input levels.
    pub input: [u16; 2],
    /// Nine-bit minimum and maximum output levels.
    pub output: [u16; 2],
    /// Input positions.
    pub x: [u16; 33],
    /// Twenty-seven-bit output values.
    pub y: [u32; 33],
}
/// GS101 and GS201 HDR bank.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Legacy<'a> {
    /// Ten-bit thresholds and sixteen-bit linear values.
    pub eotf: Option<&'a Curve<129>>,
    /// Linear gamut correction.
    pub gamut: Option<&'a LegacyGamut>,
    /// Dynamic tone mapping.
    pub tone: Option<&'a LegacyTone>,
    /// Sixteen-bit thresholds and ten-bit output codes.
    pub oetf: Option<&'a Curve<33>>,
}
/// Zuma HDR v2.2 bank with the same data types as the display controller.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Modern<'a> {
    /// Programmable piecewise curve or hardware PQ lookup.
    pub eotf: Option<&'a Eotf>,
    /// Gamut correction.
    pub gamut: Option<&'a Gamut>,
    /// Dynamic tone mapping.
    pub tone: Option<&'a Tone>,
    /// Fourteen-bit thresholds and ten-bit output codes.
    pub oetf: Option<&'a Curve<48>>,
}
/// A color pipeline owned by the caller. Disabled stages emit no table.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Hdr<'a> {
    /// Use the unmodified layer.
    #[default]
    Bypass,
    /// Full-sized first-generation LUTs.
    Legacy(Legacy<'a>),
    /// Short-table bank with optional PQ lookup.
    Modern(Modern<'a>),
}
impl Hdr<'_> {
    /// A transfer pipeline is requested.
    #[inline]
    pub const fn active(&self) -> bool {
        !matches!(self, Self::Bypass)
    }
    /// Validate the register layout, stage presence and coefficient widths.
    pub fn validate(&self, family: Family) -> Result<()> {
        match self {
            Self::Bypass => Ok(()),
            Self::Legacy(v) if family != Family::Zuma => v.validate(),
            Self::Modern(v) if family == Family::Zuma => v.validate(),
            _ => Err(Unsupported::Hdr.into()),
        }
    }
    pub(crate) fn program(&self, bank: u32, emit: &mut impl FnMut(u32, u32)) {
        let base = 0x3000 + 0x800 * bank;
        match self {
            Self::Bypass => (),
            Self::Legacy(v) => v.program(base, emit),
            Self::Modern(v) => v.program(base, emit),
        }
    }
}

fn words(base: u32, values: impl Iterator<Item = u32>, emit: &mut impl FnMut(u32, u32)) {
    for (i, word) in values.enumerate() {
        emit(base + i as u32 * 4, word);
    }
}

impl Legacy<'_> {
    fn validate(&self) -> Result<()> {
        if *self == Self::default()
            || self.eotf.is_some_and(|c| !c.fits(1023, u16::MAX))
            || self.oetf.is_some_and(|c| !c.fits(u16::MAX, 1023))
            || self.gamut.is_some_and(|g| {
                g.coefficients
                    .iter()
                    .any(|v| !(-262_144..262_144).contains(v))
                    || g.offsets.iter().any(|v| !(-65536..65536).contains(v))
            })
            || self.tone.is_some_and(|t| {
                t.luma.iter().any(|v| *v > 1023)
                    || t.input[0] > t.input[1]
                    || t.output[0] > t.output[1]
                    || t.output[1] > 511
                    || t.y.iter().any(|v| *v >= 1 << 27)
            })
        {
            return Err(Invalid::Hdr.into());
        }
        Ok(())
    }
    fn program(&self, b: u32, emit: &mut impl FnMut(u32, u32)) {
        let mut enabled = 0;
        if let Some(o) = self.oetf {
            words(b + 0xc, pairs(&o.x), emit);
            words(b + 0x50, pairs(&o.y), emit);
            enabled |= 1;
        }
        if let Some(e) = self.eotf {
            words(b + 0x94, pairs(&e.x), emit);
            words(b + 0x198, e.y.iter().copied().map(u32::from), emit);
            enabled |= 2;
        }
        if let Some(g) = self.gamut {
            words(
                b + 0x39c,
                g.coefficients.iter().map(|v| v.cast_unsigned() & 0x7_ffff),
                emit,
            );
            words(
                b + 0x3c0,
                g.offsets.iter().map(|v| v.cast_unsigned() & 0x1_ffff),
                emit,
            );
            enabled |= 4;
        }
        if let Some(t) = self.tone {
            let [r, g, blue] = t.luma.map(u32::from);
            emit(b + 0x3cc, r | (g << 10) | (blue << 20));
            emit(b + 0x3d0, pair(t.input[0], t.input[1]));
            emit(b + 0x3d4, pair(t.output[0], t.output[1]));
            words(b + 0x3d8, pairs(&t.x), emit);
            words(b + 0x41c, t.y.iter().copied(), emit);
            enabled |= 1 << 5;
        }
        emit(b + 8, enabled);
    }
}
impl Modern<'_> {
    fn validate(&self) -> Result<()> {
        if *self == Self::default()
            || self
                .eotf
                .is_some_and(|e| !e.lookup && !e.curve.fits(1023, u16::MAX))
            || self.oetf.is_some_and(|c| !c.fits(16383, 1023))
            || self
                .gamut
                .is_some_and(|g| g.offsets.iter().any(|v| !(-8192..8192).contains(v)))
            || self.tone.is_some_and(|t| {
                t.luma.iter().any(|v| *v > 4095)
                    || t.mix
                        .iter()
                        .zip([8191, 8191, 16383, 8191])
                        .any(|(v, n)| *v > n)
                    || !t.curve.fits(8191, 8191)
            })
        {
            return Err(Invalid::Hdr.into());
        }
        Ok(())
    }
    fn program(&self, b: u32, emit: &mut impl FnMut(u32, u32)) {
        let mut enabled = 1;
        if let Some(e) = self.eotf {
            emit(b + 4, u32::from(e.scaler));
            if !e.lookup {
                words(b + 0x10, pairs(&e.curve.x), emit);
                words(b + 0x60, pairs(&e.curve.y), emit);
            }
            enabled |= (1 << 16) | (u32::from(e.lookup) << 17);
        }
        if let Some(g) = self.gamut {
            words(
                b + 0xb0,
                g.coefficients.iter().map(|v| u32::from(v.cast_unsigned())),
                emit,
            );
            words(
                b + 0xd4,
                g.offsets
                    .iter()
                    .map(|v| u32::from(v.cast_unsigned() & 0x3fff)),
                emit,
            );
            enabled |= 1 << 20;
        }
        if let Some(t) = self.tone {
            words(
                b + 0xe0,
                t.luma.iter().chain(&t.mix).copied().map(u32::from),
                emit,
            );
            words(b + 0xfc, pairs(&t.curve.x), emit);
            words(b + 0x15c, pairs(&t.curve.y), emit);
            enabled |= 1 << 24;
        }
        if let Some(o) = self.oetf {
            words(b + 0x1bc, pairs(&o.x), emit);
            words(b + 0x21c, pairs(&o.y), emit);
            enabled |= 1 << 28;
        }
        emit(b, enabled);
    }
}
