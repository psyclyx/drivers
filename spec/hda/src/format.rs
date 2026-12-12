//! The stream format word programmed into `SDnFMT` and sent to a converter
//! with `SET_STREAM_FORMAT` (HDA 1.0a §3.7.1 / §7.3.4.6; Linux
//! `snd_hdac_stream_format()` and the `rate_bits[]` table in
//! `sound/hda/core/device.c`).
//!
//! ```text
//!  15   14    13..11  10..8  6..4  3..0
//! +----+-----+-------+-----+-----+-----+
//! |TYPE|BASE | MULT  | DIV |BITS |CHAN |
//! +----+-----+-------+-----+-----+-----+
//! ```
//!
//! rate = base (48 kHz or 44.1 kHz) × (MULT + 1) / (DIV + 1).

use hw::bitfield;

bitfield! {
    /// Stream format (`AC_FMT_*`).
    pub struct StreamFormat(u16) {
        /// Channels minus one (`AC_FMT_CHAN_MASK`).
        CHAN: [0..4],
        /// Bits per sample code (`AC_FMT_BITS_MASK`): 0 = 8, 1 = 16, 2 = 20, 3 = 24, 4 = 32.
        BITS: [4..7],
        /// Rate divisor minus one (`AC_FMT_DIV_MASK`).
        DIV: [8..11],
        /// Rate multiplier minus one (`AC_FMT_MULT_MASK`).
        MULT: [11..14],
        /// Rate base: 0 = 48 kHz, 1 = 44.1 kHz (`AC_FMT_BASE_44K`).
        BASE: [14],
        /// Stream type: 0 = PCM, 1 = non-PCM (`AC_FMT_TYPE_NON_PCM`).
        TYPE: [15],
    }
}

/// One row of Linux's `rate_bits[]`: a sample rate, its `AC_PAR_PCM` bit
/// (`None` for the rate that is not auto-detected) and the format word's
/// rate bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RateEntry {
    /// Sample rate in Hz.
    pub hz: u32,
    /// Bit in the `PCM` parameter advertising this rate, if any.
    pub pcm_bit: Option<u8>,
    /// Format word rate bits (`HDA_RATE(base, mult, div)`).
    pub fmt: u16,
}

const fn hda_rate(base44: bool, mult: u16, div: u16) -> u16 {
    ((base44 as u16) << 14) | ((mult - 1) << 11) | ((div - 1) << 8)
}

/// Linux `rate_bits[]`, in order: bits 0..10 of `AC_PAR_PCM` map to the
/// first eleven rows (`AC_PAR_PCM_RATE_BITS`); 9600 Hz is only reachable
/// by explicit request.
pub const RATE_TABLE: [RateEntry; 12] = [
    RateEntry {
        hz: 8000,
        pcm_bit: Some(0),
        fmt: hda_rate(false, 1, 6),
    },
    RateEntry {
        hz: 11025,
        pcm_bit: Some(1),
        fmt: hda_rate(true, 1, 4),
    },
    RateEntry {
        hz: 16000,
        pcm_bit: Some(2),
        fmt: hda_rate(false, 1, 3),
    },
    RateEntry {
        hz: 22050,
        pcm_bit: Some(3),
        fmt: hda_rate(true, 1, 2),
    },
    RateEntry {
        hz: 32000,
        pcm_bit: Some(4),
        fmt: hda_rate(false, 2, 3),
    },
    RateEntry {
        hz: 44100,
        pcm_bit: Some(5),
        fmt: hda_rate(true, 1, 1),
    },
    RateEntry {
        hz: 48000,
        pcm_bit: Some(6),
        fmt: hda_rate(false, 1, 1),
    },
    RateEntry {
        hz: 88200,
        pcm_bit: Some(7),
        fmt: hda_rate(true, 2, 1),
    },
    RateEntry {
        hz: 96000,
        pcm_bit: Some(8),
        fmt: hda_rate(false, 2, 1),
    },
    RateEntry {
        hz: 176_400,
        pcm_bit: Some(9),
        fmt: hda_rate(true, 4, 1),
    },
    RateEntry {
        hz: 192_000,
        pcm_bit: Some(10),
        fmt: hda_rate(false, 4, 1),
    },
    RateEntry {
        hz: 9600,
        pcm_bit: None,
        fmt: hda_rate(false, 1, 5),
    },
];

/// Number of `AC_PAR_PCM` rate bits Linux interprets (`AC_PAR_PCM_RATE_BITS`).
pub const PCM_RATE_BITS: u8 = 11;

/// `BITS` field codes.
pub mod bits {
    /// 8-bit samples.
    pub const B8: u16 = 0;
    /// 16-bit samples.
    pub const B16: u16 = 1;
    /// 20-bit samples (in a 32-bit container).
    pub const B20: u16 = 2;
    /// 24-bit samples (in a 32-bit container).
    pub const B24: u16 = 3;
    /// 32-bit samples.
    pub const B32: u16 = 4;
}

impl StreamFormat {
    /// The rate bits of the format word (`format & 0xff00`), as
    /// `snd_hdac_is_supported_format` compares them.
    pub const RATE_MASK: u16 = 0xff00;

    /// `snd_hdac_stream_format(channels, bits, rate)`: `None` where Linux
    /// returns 0 (an unknown rate, 0 or more than 16 channels, a bit depth
    /// other than 8/16/20/24/32).
    #[must_use]
    pub const fn pcm(channels: u8, bits: u8, rate: u32) -> Option<Self> {
        let mut i = 0;
        let mut val: Option<u16> = None;
        while i < RATE_TABLE.len() {
            if RATE_TABLE[i].hz == rate {
                val = Some(RATE_TABLE[i].fmt);
                break;
            }
            i += 1;
        }
        let Some(mut val) = val else {
            return None;
        };
        if channels == 0 || channels > 16 {
            return None;
        }
        val |= (channels - 1) as u16;
        val |= match bits {
            8 => bits::B8,
            16 => bits::B16,
            20 => bits::B20,
            24 => bits::B24,
            32 => bits::B32,
            _ => return None,
        } << 4;
        Some(Self(val))
    }

    /// `snd_hdac_spdif_stream_format`: a PCM format with the non-PCM type
    /// bit when the S/PDIF control says non-audio (`AC_DIG1_NONAUDIO`).
    #[must_use]
    pub const fn spdif(channels: u8, bits: u8, rate: u32, non_audio: bool) -> Option<Self> {
        match Self::pcm(channels, bits, rate) {
            Some(f) if non_audio => Some(Self(f.0 | 1 << 15)),
            other => other,
        }
    }

    /// Channel count, 1..=16.
    #[inline]
    #[must_use]
    pub const fn channels(self) -> u8 {
        (self.0 & 0xf) as u8 + 1
    }
    /// Bits per sample, `None` for a reserved code.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> Option<u8> {
        match (self.0 >> 4) & 7 {
            bits::B8 => Some(8),
            bits::B16 => Some(16),
            bits::B20 => Some(20),
            bits::B24 => Some(24),
            bits::B32 => Some(32),
            _ => None,
        }
    }
    /// Bytes one sample occupies on the link and in memory: 8-bit samples
    /// take one byte, 16-bit two, 20/24/32-bit four (HDA 1.0a §4.5.1).
    #[inline]
    #[must_use]
    pub const fn sample_bytes(self) -> Option<u8> {
        match self.bits() {
            Some(8) => Some(1),
            Some(16) => Some(2),
            Some(_) => Some(4),
            None => None,
        }
    }
    /// Bytes per frame (all channels of one sample).
    #[inline]
    #[must_use]
    pub const fn frame_bytes(self) -> Option<u32> {
        match self.sample_bytes() {
            Some(b) => Some(b as u32 * self.channels() as u32),
            None => None,
        }
    }
    /// The sample rate in Hz: base × (MULT + 1) / (DIV + 1), computed for
    /// every encoding (not only the table rows), rounded down.
    #[inline]
    #[must_use]
    pub const fn rate(self) -> u32 {
        let base: u32 = if self.0 & (1 << 14) != 0 {
            44100
        } else {
            48000
        };
        let mult = ((self.0 >> 11) & 7) as u32 + 1;
        let div = ((self.0 >> 8) & 7) as u32 + 1;
        base * mult / div
    }
    /// Bytes per second of the stream at this format, or `None` for a
    /// reserved bit depth.
    #[inline]
    #[must_use]
    pub const fn bytes_per_second(self) -> Option<u32> {
        match self.frame_bytes() {
            Some(fb) => Some(fb * self.rate()),
            None => None,
        }
    }
    /// Is the stream non-PCM?
    #[inline]
    #[must_use]
    pub const fn is_non_pcm(self) -> bool {
        self.0 & (1 << 15) != 0
    }
    /// The `RATE_TABLE` row whose rate bits these are, if the encoding is
    /// one Linux produces.
    #[must_use]
    pub const fn rate_entry(self) -> Option<RateEntry> {
        let rate = self.0 & Self::RATE_MASK;
        let mut i = 0;
        while i < RATE_TABLE.len() {
            if RATE_TABLE[i].fmt == rate {
                return Some(RATE_TABLE[i]);
            }
            i += 1;
        }
        None
    }

    /// `snd_hdac_is_supported_format` for a PCM converter: the rate is one
    /// the `PCM` parameter advertises (bits 0..10) and the bit depth one it
    /// advertises (bits 16..20); `stream_caps` must include PCM.
    #[must_use]
    pub fn is_supported(self, pcm: u32, stream_caps: u32) -> bool {
        let Some(entry) = self.rate_entry() else {
            return false;
        };
        let Some(bit) = entry.pcm_bit else {
            return false;
        };
        if pcm & (1 << bit) == 0 {
            return false;
        }
        if stream_caps & 1 == 0 {
            return false;
        }
        let depth_bit = match (self.0 >> 4) & 7 {
            bits::B8 => 16,
            bits::B16 => 17,
            bits::B20 => 18,
            bits::B24 => 19,
            bits::B32 => 20,
            _ => return false,
        };
        pcm & (1 << depth_bit) != 0
    }
}

/// Rates advertised by an `AC_PAR_PCM` value, in table order.
pub fn supported_rates(pcm: u32) -> impl Iterator<Item = u32> {
    RATE_TABLE
        .iter()
        .filter(move |e| matches!(e.pcm_bit, Some(b) if pcm & (1 << b) != 0))
        .map(|e| e.hz)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_values() {
        // 48 kHz, 16-bit, stereo: the azx_pcm_hw default.
        let f = StreamFormat::pcm(2, 16, 48000).unwrap();
        assert_eq!(f.0, 0x0011);
        assert_eq!((f.channels(), f.bits(), f.rate()), (2, Some(16), 48000));
        assert_eq!(f.frame_bytes(), Some(4));
        assert_eq!(f.bytes_per_second(), Some(192_000));
        let f = StreamFormat::pcm(2, 24, 44100).unwrap();
        assert_eq!(f.0, 0x4031);
        assert_eq!(f.rate(), 44100);
        assert_eq!(f.frame_bytes(), Some(8));
        assert_eq!(StreamFormat::pcm(8, 32, 192_000).unwrap().0, 0x1847);
        assert_eq!(StreamFormat::pcm(1, 8, 8000).unwrap().0, 0x0500);
        assert_eq!(StreamFormat::pcm(2, 16, 9600).unwrap().rate(), 9600);
        assert!(StreamFormat::pcm(0, 16, 48000).is_none());
        assert!(StreamFormat::pcm(17, 16, 48000).is_none());
        assert!(StreamFormat::pcm(2, 12, 48000).is_none());
        assert!(StreamFormat::pcm(2, 16, 47999).is_none());
        assert!(
            StreamFormat::spdif(2, 16, 48000, true)
                .unwrap()
                .is_non_pcm()
        );
        // QEMU's PCM formats: 16-bit, 16..96 kHz (bits 2..8).
        let qemu = (1 << 17) | 0x1fc;
        assert_eq!(
            supported_rates(qemu).collect::<std::vec::Vec<_>>(),
            [16000, 22050, 32000, 44100, 48000, 88200, 96000]
        );
        assert!(
            StreamFormat::pcm(2, 16, 48000)
                .unwrap()
                .is_supported(qemu, 1)
        );
        assert!(
            !StreamFormat::pcm(2, 16, 8000)
                .unwrap()
                .is_supported(qemu, 1)
        );
        assert!(
            !StreamFormat::pcm(2, 24, 48000)
                .unwrap()
                .is_supported(qemu, 1)
        );
        assert!(
            !StreamFormat::pcm(2, 16, 48000)
                .unwrap()
                .is_supported(qemu, 0)
        );
    }

    proptest! {
        /// Every (channels, bits, rate) Linux accepts round-trips through
        /// the word; everything else is rejected exactly as Linux rejects it.
        #[test]
        fn roundtrip(ch in 0u8..20, bits in prop::sample::select(&[8u8, 16, 20, 24, 32, 0, 12, 31]), idx in 0usize..13) {
            let rate = if idx < RATE_TABLE.len() { RATE_TABLE[idx].hz } else { 12345 };
            let f = StreamFormat::pcm(ch, bits, rate);
            let valid = (1..=16).contains(&ch) && [8, 16, 20, 24, 32].contains(&bits) && idx < RATE_TABLE.len();
            prop_assert_eq!(f.is_some(), valid);
            if let Some(f) = f {
                prop_assert_eq!(f.channels(), ch);
                prop_assert_eq!(f.bits(), Some(bits));
                prop_assert_eq!(f.rate(), rate);
                prop_assert_eq!(f.rate_entry().map(|e| e.hz), Some(rate));
                prop_assert!(!f.is_non_pcm());
            }
        }

        #[test]
        fn rate_formula_total(raw: u16) {
            let f = StreamFormat(raw);
            let base = if raw & (1 << 14) != 0 { 44100 } else { 48000 };
            let mult = u32::from((raw >> 11) & 7) + 1;
            let div = u32::from((raw >> 8) & 7) + 1;
            prop_assert_eq!(f.rate(), base * mult / div);
            prop_assert_eq!(f.channels(), (raw & 0xf) as u8 + 1);
        }

        /// `StreamFormat::pcm` agrees with `snd_hdac_stream_format` for every
        /// input, and the decoders invert it.
        #[test]
        fn format_matches_linux(ch in 0u8..20, bits in 0u8..40, idx in 0usize..14, non_audio: bool) {
            let rate = RATE_TABLE.get(idx).map_or(12_345 + idx as u32, |e| e.hz);
            let f = StreamFormat::pcm(ch, bits, rate);
            let linux: Option<u16> = (|| {
                let e = RATE_TABLE.iter().find(|e| e.hz == rate)?;
                if ch == 0 || ch > 16 { return None; }
                let b = match bits { 8 => 0, 16 => 1, 20 => 2, 24 => 3, 32 => 4, _ => return None } << 4;
                Some(e.fmt | u16::from(ch - 1) | b)
            })();
            prop_assert_eq!(f.map(|f| f.0), linux);
            if let Some(f) = f {
                prop_assert_eq!(f.channels(), ch);
                prop_assert_eq!(f.bits(), Some(bits));
                prop_assert_eq!(f.rate(), rate);
                let s = StreamFormat::spdif(ch, bits, rate, non_audio).unwrap();
                prop_assert_eq!(s.is_non_pcm(), non_audio);
                prop_assert_eq!(s.0 & 0x7fff, f.0);
                prop_assert_eq!(f.bytes_per_second(), f.frame_bytes().map(|fb| fb * rate));
            }
        }
    }
}
