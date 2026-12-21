//! Supplemental HDR metadata shared by MFC direct and queue operation.
//!
//! mfc_core_reg_api.c uses thirty words to carry one window of ST 2094-40
//! data. Larger payloads can be obtained through the raw SEI DMA interface.

use crate::{Fault, Invalid, Result, params::bit};
use video::{Arena, Span};

/// One cumulative MaxRGB distribution point.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Percentile {
    /// Percentile, 0–100.
    pub percentage: u8,
    /// 17-bit MaxRGB value.
    pub value: u32,
}

/// Tone-mapping spline parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ToneMap {
    /// Twelve-bit knee coordinates.
    pub knee: [u16; 2],
    /// Valid control points.
    pub count: u8,
    /// Ten-bit Bézier control points.
    pub anchors: [u16; 15],
}

/// HDR10+ fields exposed in the single-window MFC register ABI.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HdrPlus {
    /// ITU-T T.35 country code.
    pub country: u8,
    /// Terminal provider code as carried by MFC.
    pub provider: u8,
    /// Provider-oriented code.
    pub oriented: u16,
    /// Application identifier.
    pub application: u8,
    /// Application version.
    pub version: u8,
    /// 27-bit targeted display maximum luminance.
    pub target: u32,
    /// Targeted display actual peak luminance flag.
    pub target_actual: bool,
    /// Maximum values for the three color components.
    pub max_scl: [u32; 3],
    /// Average MaxRGB.
    pub average: u32,
    /// Distribution entries in use.
    pub count: u8,
    /// Cumulative distribution of MaxRGB.
    pub distribution: [Percentile; 15],
    /// Ten-bit fraction of bright pixels.
    pub bright: u16,
    /// Mastering display actual peak luminance flag.
    pub mastering_actual: bool,
    /// Optional tone mapping.
    pub tone: Option<ToneMap>,
    /// Six-bit saturation mapping weight.
    pub saturation: Option<u8>,
}

impl HdrPlus {
    /// Encode one window. Unused distribution and curve entries are cleared.
    pub fn words(&self) -> Result<[u32; 30]> {
        if self.target >= 1 << 27
            || self.max_scl.iter().any(|&v| v >= 1 << 17)
            || self.average >= 1 << 17
            || self.count > 15
            || self.bright >= 1 << 10
            || self.saturation.is_some_and(|v| v >= 64)
        {
            return Err(Invalid::Metadata.into());
        }
        let mut w = [0; 30];
        let [lo, hi] = self.oriented.to_le_bytes();
        w[0] = u32::from_le_bytes([self.country, self.provider, 0, hi]);
        w[1] = u32::from_le_bytes([lo, self.application, self.version, 1]);
        w[2] = self.target | bit(self.target_actual, 27);
        w[3..6].copy_from_slice(&self.max_scl);
        w[6] = self.average | u32::from(self.count) << 17;
        for (i, d) in self.distribution[..usize::from(self.count)]
            .iter()
            .enumerate()
        {
            if d.percentage > 100 || d.value >= 1 << 17 {
                return Err(Invalid::Metadata.into());
            }
            w[7 + i] = u32::from(d.percentage) | d.value << 7;
        }
        w[22] =
            u32::from(self.bright) | bit(self.mastering_actual, 10) | bit(self.tone.is_some(), 11);
        if let Some(t) = self.tone {
            if t.count > 15 || t.knee.iter().any(|&v| v >= 4096) {
                return Err(Invalid::Metadata.into());
            }
            w[23] = u32::from(t.knee[0]) | u32::from(t.knee[1]) << 12 | u32::from(t.count) << 24;
            for (i, &a) in t.anchors[..usize::from(t.count)].iter().enumerate() {
                if a >= 1024 {
                    return Err(Invalid::Metadata.into());
                }
                w[24 + i / 3] |= u32::from(a) << (10 * (i % 3));
            }
        }
        if let Some(s) = self.saturation {
            w[29] = 1 | u32::from(s) << 1;
        }
        Ok(w)
    }

    /// Decode the register payload. Multi-window streams need raw SEI.
    pub fn decode(w: &[u32; 30]) -> Result<Self> {
        if (w[1] >> 24) & 3 != 1 {
            return Err(Fault::Metadata.into());
        }
        let count = ((w[6] >> 17) & 15) as u8;
        let mut distribution = [Percentile::default(); 15];
        for i in 0..usize::from(count) {
            let v = w[7 + i];
            let percentage = (v & 127) as u8;
            if percentage > 100 {
                return Err(Fault::Metadata.into());
            }
            distribution[i] = Percentile {
                percentage,
                value: (v >> 7) & 0x1_ffff,
            };
        }
        let tone = if w[22] & (1 << 11) == 0 {
            None
        } else {
            let mut t = ToneMap {
                knee: [(w[23] & 4095) as u16, ((w[23] >> 12) & 4095) as u16],
                count: ((w[23] >> 24) & 15) as u8,
                anchors: [0; 15],
            };
            for i in 0..usize::from(t.count) {
                t.anchors[i] = ((w[24 + i / 3] >> (10 * (i % 3))) & 1023) as u16;
            }
            Some(t)
        };
        Ok(Self {
            country: w[0] as u8,
            provider: (w[0] >> 8) as u8,
            oriented: u16::from_le_bytes([w[1] as u8, (w[0] >> 24) as u8]),
            application: (w[1] >> 8) as u8,
            version: (w[1] >> 16) as u8,
            target: w[2] & 0x07ff_ffff,
            target_actual: w[2] & (1 << 27) != 0,
            max_scl: core::array::from_fn(|i| w[3 + i] & 0x1_ffff),
            average: w[6] & 0x1_ffff,
            count,
            distribution,
            bright: (w[22] & 1023) as u16,
            mastering_actual: w[22] & (1 << 10) != 0,
            tone,
            saturation: (w[29] & 1 != 0).then_some(((w[29] >> 1) & 63) as u8),
        })
    }
}

/// Resolve a raw metadata record. Each slot begins with payload type
/// and size in little-endian order, followed by bytes. Multiple records
/// may be concatenated by firmware.
pub fn record(arena: Arena, address: u32, bytes: u32) -> Result<Span> {
    let offset = arena.offset(address).ok_or(Fault::Metadata)?;
    let span = Span::new(offset, bytes);
    if !address.is_multiple_of(4) || !(8..=1024).contains(&bytes) || !span.fits(arena.bytes()) {
        return Err(Fault::Metadata.into());
    }
    Ok(span)
}

/// Return the first payload and any leftover bytes from a DMA record.
pub fn payload(record: &[u8]) -> Result<(u32, &[u8], &[u8])> {
    let (kind, rest) = record.split_first_chunk::<4>().ok_or(Fault::Metadata)?;
    let (len, rest) = rest.split_first_chunk::<4>().ok_or(Fault::Metadata)?;
    let (data, extra) = rest
        .split_at_checked(u32::from_le_bytes(*len) as usize)
        .ok_or(Fault::Metadata)?;
    Ok((u32::from_le_bytes(*kind), data, extra))
}
