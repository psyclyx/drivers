//! AudioStreaming interface and endpoint descriptors (UAC1 4.5–4.6,
//! UAC2 4.9–4.10, Frmts 2.0), sample-rate sets and the UAC2 range
//! parameter block (UAC2 5.2.3.3).

use pure_hw::ByteSource;

use super::{DT_CS_ENDPOINT, DT_CS_INTERFACE, Uac, u24_at};

/// `UAC_AS_GENERAL`.
pub const AS_GENERAL: u8 = 0x01;
/// `UAC_FORMAT_TYPE` (descriptor subtype).
pub const FORMAT_TYPE: u8 = 0x02;
/// `UAC_EP_GENERAL`.
pub const EP_GENERAL: u8 = 0x01;

/// `UAC_FORMAT_TYPE_I`.
pub const FORMAT_TYPE_I: u8 = 0x1;
/// `UAC_FORMAT_TYPE_II`.
pub const FORMAT_TYPE_II: u8 = 0x2;
/// `UAC_FORMAT_TYPE_III`.
pub const FORMAT_TYPE_III: u8 = 0x3;

/// Type I format tags (`wFormatTag`, UAC1 Frmts A.1.1).
pub mod tag {
    /// `UAC_FORMAT_TYPE_I_UNDEFINED`.
    pub const TYPE_I_UNDEFINED: u16 = 0x0;
    /// `UAC_FORMAT_TYPE_I_PCM`.
    pub const PCM: u16 = 0x1;
    /// `UAC_FORMAT_TYPE_I_PCM8`.
    pub const PCM8: u16 = 0x2;
    /// `UAC_FORMAT_TYPE_I_IEEE_FLOAT`.
    pub const IEEE_FLOAT: u16 = 0x3;
    /// `UAC_FORMAT_TYPE_I_ALAW`.
    pub const ALAW: u16 = 0x4;
    /// `UAC_FORMAT_TYPE_I_MULAW`.
    pub const MULAW: u16 = 0x5;
    /// `UAC_FORMAT_TYPE_II_MPEG`.
    pub const MPEG: u16 = 0x1001;
    /// `UAC_FORMAT_TYPE_II_AC3`.
    pub const AC3: u16 = 0x1002;
}

/// `UAC2_FORMAT_TYPE_I_RAW_DATA` (bmFormats bit 31).
pub const UAC2_FORMAT_TYPE_I_RAW_DATA: u32 = 1 << 31;

/// Class-specific isochronous endpoint bmAttributes (`UAC_EP_CS_ATTR_*`).
pub mod ep_attr {
    /// `UAC_EP_CS_ATTR_SAMPLE_RATE`: the endpoint has a sampling-frequency control.
    pub const SAMPLE_RATE: u8 = 0x01;
    /// `UAC_EP_CS_ATTR_PITCH_CONTROL`.
    pub const PITCH_CONTROL: u8 = 0x02;
    /// `UAC_EP_CS_ATTR_FILL_MAX`: packets must be padded to wMaxPacketSize.
    pub const FILL_MAX: u8 = 0x80;
}

/// UAC2 endpoint control: pitch (`UAC2_CONTROL_PITCH`, bits 1:0 of bmControls).
pub const UAC2_CONTROL_PITCH: u8 = 0x03;

/// AS general, both releases (`struct uac1_as_header_descriptor`,
/// `struct uac2_as_header_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AsGeneral {
    /// bTerminalLink.
    pub terminal_link: u8,
    /// bDelay (UAC1; 0 for UAC2).
    pub delay: u8,
    /// bmControls (UAC2; 0 for UAC1).
    pub controls: u8,
    /// bFormatType (UAC2; 0 for UAC1, where the format type descriptor
    /// carries it).
    pub format_type: u8,
    /// wFormatTag (UAC1) widened, or bmFormats (UAC2).
    pub formats: u32,
    /// bNrChannels (UAC2; 0 for UAC1, where the format type carries it).
    pub nr_channels: u8,
    /// bmChannelConfig (UAC2).
    pub channel_config: u32,
    /// iChannelNames (UAC2).
    pub channel_names: u8,
}

impl AsGeneral {
    /// bLength of the UAC1 form (`UAC_DT_AS_HEADER_SIZE`).
    pub const SIZE_V1: usize = 7;
    /// bLength of the UAC2 form.
    pub const SIZE_V2: usize = 16;

    /// Parse (`snd_usb_get_audioformat_uac12`: "invalid UAC_AS_GENERAL
    /// desc" when shorter than the structure).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uac: Uac) -> Option<Self> {
        let min = match uac {
            Uac::V1 => Self::SIZE_V1,
            Uac::V2 => Self::SIZE_V2,
        };
        if b.len() < min
            || usize::from(b.u8_at(0)) < min
            || b.u8_at(1) != DT_CS_INTERFACE
            || b.u8_at(2) != AS_GENERAL
        {
            return None;
        }
        Some(match uac {
            Uac::V1 => Self {
                terminal_link: b.u8_at(3),
                delay: b.u8_at(4),
                formats: u32::from(b.u16_at(5)),
                ..Self::default()
            },
            Uac::V2 => Self {
                terminal_link: b.u8_at(3),
                delay: 0,
                controls: b.u8_at(4),
                format_type: b.u8_at(5),
                formats: b.u32_at(6),
                nr_channels: b.u8_at(10),
                channel_config: b.u32_at(11),
                channel_names: b.u8_at(15),
            },
        })
    }
}

/// A format type descriptor, both releases, types I, II and III
/// (`struct uac_format_type_i_*_descriptor`, `uac_format_type_ii_*`,
/// `uac2_format_type_i_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FormatType {
    /// bFormatType.
    pub format_type: u8,
    /// bNrChannels (UAC1 types I/III; 0 otherwise).
    pub nr_channels: u8,
    /// bSubframeSize (UAC1) / bSubslotSize (UAC2), types I/III.
    pub subframe_size: u8,
    /// bBitResolution, types I/III.
    pub bit_resolution: u8,
    /// wMaxBitRate, type II.
    pub max_bit_rate: u16,
    /// wSamplesPerFrame, type II.
    pub samples_per_frame: u16,
    /// bLength.
    pub length: u8,
}

impl FormatType {
    /// Parse: the bLength minimum is `snd_usb_get_audioformat_uac12`'s
    /// (8 for UAC1, 6 for UAC2), and type II needs its bit-rate fields.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uac: Uac) -> Option<Self> {
        let min = match uac {
            Uac::V1 => 8,
            Uac::V2 => 6,
        };
        if b.len() < min
            || usize::from(b.u8_at(0)) < min
            || b.u8_at(1) != DT_CS_INTERFACE
            || b.u8_at(2) != FORMAT_TYPE
        {
            return None;
        }
        let format_type = b.u8_at(3);
        let length = b.u8_at(0);
        if format_type == FORMAT_TYPE_II {
            if b.len() < 8 {
                return None;
            }
            return Some(Self {
                format_type,
                max_bit_rate: b.u16_at(4),
                samples_per_frame: b.u16_at(6),
                length,
                ..Self::default()
            });
        }
        Some(match uac {
            Uac::V1 => Self {
                format_type,
                nr_channels: b.u8_at(4),
                subframe_size: b.u8_at(5),
                bit_resolution: b.u8_at(6),
                length,
                ..Self::default()
            },
            Uac::V2 => Self {
                format_type,
                subframe_size: b.u8_at(4),
                bit_resolution: b.u8_at(5),
                length,
                ..Self::default()
            },
        })
    }

    /// Where a UAC1 descriptor of this type keeps bSamFreqType
    /// (`parse_audio_format_rates_v1`'s `offset`: 7 for types I/III, 8
    /// for type II).
    #[must_use]
    pub const fn rates_offset_v1(&self) -> usize {
        if self.format_type == FORMAT_TYPE_II {
            8
        } else {
            7
        }
    }
}

/// The class-specific isochronous audio data endpoint (`struct
/// uac_iso_endpoint_descriptor`, `struct uac2_iso_endpoint_descriptor`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsoEndpoint {
    /// bmAttributes.
    pub attributes: u8,
    /// bmControls (UAC2; 0 for UAC1).
    pub controls: u8,
    /// bLockDelayUnits.
    pub lock_delay_units: u8,
    /// wLockDelay.
    pub lock_delay: u16,
}

impl IsoEndpoint {
    /// bLength of the UAC1 form (`UAC_ISO_ENDPOINT_DESC_SIZE`).
    pub const SIZE_V1: usize = 7;
    /// bLength of the UAC2 form.
    pub const SIZE_V2: usize = 8;

    /// Parse (`parse_uac_endpoint_attributes`: CS_ENDPOINT, EP_GENERAL,
    /// bLength >= 7, and the UAC2 structure size for UAC2).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uac: Uac) -> Option<Self> {
        let min = match uac {
            Uac::V1 => Self::SIZE_V1,
            Uac::V2 => Self::SIZE_V2,
        };
        if b.len() < min
            || usize::from(b.u8_at(0)) < min
            || b.u8_at(1) != DT_CS_ENDPOINT
            || b.u8_at(2) != EP_GENERAL
        {
            return None;
        }
        Some(match uac {
            Uac::V1 => Self {
                attributes: b.u8_at(3),
                controls: 0,
                lock_delay_units: b.u8_at(4),
                lock_delay: b.u16_at(5),
            },
            Uac::V2 => Self {
                attributes: b.u8_at(3),
                controls: b.u8_at(4),
                lock_delay_units: b.u8_at(5),
                lock_delay: b.u16_at(6),
            },
        })
    }

    /// Encode the form of release `uac`; the result's first byte is its
    /// length.
    #[must_use]
    pub fn to_bytes(&self, uac: Uac) -> [u8; 8] {
        let d = self.lock_delay.to_le_bytes();
        match uac {
            Uac::V1 => [
                7,
                DT_CS_ENDPOINT,
                EP_GENERAL,
                self.attributes,
                self.lock_delay_units,
                d[0],
                d[1],
                0,
            ],
            Uac::V2 => [
                8,
                DT_CS_ENDPOINT,
                EP_GENERAL,
                self.attributes,
                self.controls,
                self.lock_delay_units,
                d[0],
                d[1],
            ],
        }
    }

    /// `parse_uac_endpoint_attributes`: the attributes in UAC1 terms. For
    /// UAC2 only FILL_MAX survives from bmAttributes and a pitch control in
    /// bmControls becomes `PITCH_CONTROL`.
    #[must_use]
    pub const fn v1_attributes(&self, uac: Uac) -> u8 {
        match uac {
            Uac::V1 => self.attributes,
            Uac::V2 => {
                let mut a = self.attributes & ep_attr::FILL_MAX;
                if self.controls & UAC2_CONTROL_PITCH != 0 {
                    a |= ep_attr::PITCH_CONTROL;
                }
                a
            }
        }
    }
}

/// Sub-ranges a [`RateSet`] keeps.
pub const MAX_RATE_RANGES: usize = 16;
/// Linux `MAX_NR_RATES`: the most discrete rates a format may list.
pub const MAX_NR_RATES: u32 = 1024;

/// One sub-range: `min, min+res, ..., <= max`; `res == 0` is the single
/// rate `min` (UAC2 5.2.3.3 layout-3 sub-range, or one discrete UAC1 rate
/// as `(r, r, 0)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct RateRange {
    /// dMIN.
    pub min: u32,
    /// dMAX.
    pub max: u32,
    /// dRES.
    pub res: u32,
}

impl RateRange {
    /// A single rate.
    #[must_use]
    pub const fn single(rate: u32) -> Self {
        Self {
            min: rate,
            max: rate,
            res: 0,
        }
    }
    /// How many rates it holds.
    #[must_use]
    pub const fn count(&self) -> u32 {
        if self.max < self.min {
            return 0;
        }
        match (self.max - self.min).checked_div(self.res) {
            Some(k) => k.saturating_add(1),
            None => 1,
        }
    }
    /// Does it hold `rate`?
    #[must_use]
    pub const fn contains(&self, rate: u32) -> bool {
        if rate < self.min || rate > self.max {
            return false;
        }
        if self.res == 0 {
            rate == self.min
        } else {
            (rate - self.min).is_multiple_of(self.res)
        }
    }
    /// The largest rate it holds.
    #[must_use]
    pub const fn last(&self) -> u32 {
        if self.max < self.min {
            return self.min;
        }
        match (self.max - self.min).checked_div(self.res) {
            Some(k) => self.min + k * self.res,
            None => self.min,
        }
    }
}

/// The sample rates a format supports: Linux's `rates`/`rate_min`/
/// `rate_max`/`rate_table` without the allocation. Either continuous
/// (`SNDRV_PCM_RATE_CONTINUOUS`, any rate in `[min, max]`) or a list of
/// sub-ranges whose union is Linux's `rate_table`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct RateSet {
    ranges: [RateRange; MAX_RATE_RANGES],
    n: u8,
    /// Continuous: `ranges[0]` is `[rate_min, rate_max]`.
    pub continuous: bool,
    /// Sub-ranges that did not fit and were dropped.
    pub dropped: u16,
}

impl RateSet {
    /// No rates.
    pub const EMPTY: Self = Self {
        ranges: [RateRange {
            min: 0,
            max: 0,
            res: 0,
        }; MAX_RATE_RANGES],
        n: 0,
        continuous: false,
        dropped: 0,
    };

    /// Any rate in `[min, max]`.
    #[must_use]
    pub const fn continuous(min: u32, max: u32) -> Self {
        let mut s = Self::EMPTY;
        s.ranges[0] = RateRange { min, max, res: 1 };
        s.n = 1;
        s.continuous = true;
        s
    }

    /// Add a sub-range (dropped and counted when full).
    pub fn push(&mut self, r: RateRange) {
        if usize::from(self.n) < MAX_RATE_RANGES {
            self.ranges[usize::from(self.n)] = r;
            self.n += 1;
        } else {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// The sub-ranges.
    #[must_use]
    pub fn ranges(&self) -> &[RateRange] {
        &self.ranges[..usize::from(self.n)]
    }

    /// Mutable sub-ranges (for Linux's per-device rate fix-ups).
    pub fn ranges_mut(&mut self) -> &mut [RateRange] {
        &mut self.ranges[..usize::from(self.n)]
    }

    /// Linux `nr_rates`: discrete rates listed (0 when continuous).
    #[must_use]
    pub fn count(&self) -> u32 {
        if self.continuous {
            return 0;
        }
        self.ranges()
            .iter()
            .fold(0u32, |a, r| a.saturating_add(r.count()))
    }

    /// Is the set empty?
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// `rate_min`.
    #[must_use]
    pub fn min(&self) -> Option<u32> {
        self.ranges().iter().map(|r| r.min).min()
    }

    /// `rate_max`.
    #[must_use]
    pub fn max(&self) -> Option<u32> {
        if self.continuous {
            return self.ranges().first().map(|r| r.max);
        }
        self.ranges().iter().map(RateRange::last).max()
    }

    /// `find_format`'s rate test: in `[rate_min, rate_max]` and, unless
    /// continuous, in the table.
    #[must_use]
    pub fn contains(&self, rate: u32) -> bool {
        self.ranges().iter().any(|r| r.contains(rate))
    }
}

/// `parse_audio_format_rates_v1` over a UAC1 format type descriptor: the
/// rate type byte at `offset` (7 for types I/III, 8 for type II), then
/// either `n` discrete 3-byte rates or (`n == 0`) the continuous lower and
/// upper bounds. `None` for "invalid UAC_FORMAT_TYPE desc" (too short for
/// its table) and "All rates were zero". Zero rates are skipped.
#[must_use]
pub fn rates_v1<B: ByteSource + ?Sized>(b: &B, offset: usize) -> Option<RateSet> {
    if b.len() <= offset {
        return None;
    }
    let n = usize::from(b.u8_at(offset));
    let need = offset + 1 + 3 * if n == 0 { 2 } else { n };
    if usize::from(b.u8_at(0)) < need || b.len() < need {
        return None;
    }
    if n == 0 {
        return Some(RateSet::continuous(
            u24_at(b, offset + 1),
            u24_at(b, offset + 4),
        ));
    }
    let mut s = RateSet::EMPTY;
    for i in 0..n {
        let rate = u24_at(b, offset + 1 + 3 * i);
        if rate != 0 {
            s.push(RateRange::single(rate));
        }
    }
    if s.is_empty() && s.dropped == 0 {
        return None;
    }
    Some(s)
}

/// The UAC2 layout-3 range block's wNumSubRanges.
#[must_use]
pub fn range_count<B: ByteSource + ?Sized>(b: &B) -> u16 {
    if b.len() < 2 { 0 } else { b.u16_at(0) }
}

/// Bytes a layout-3 range block of `n` sub-ranges takes (`2 + 12 n`).
#[must_use]
pub const fn range_block_len(n: u16) -> usize {
    2 + 12 * n as usize
}

/// `parse_uac2_sample_rate_range` over a GET_RANGE(SAM_FREQ) reply of
/// `len` bytes: sub-ranges with a negative bound or `max < min` are
/// skipped; the first with `res == 1` makes the set continuous and ends
/// the parse; the total is capped at [`MAX_NR_RATES`] ("invalid uac2
/// rates"). Sub-ranges the reply is too short to hold are ignored (Linux
/// reads zeros from its zeroed buffer there), and so are sub-ranges that
/// would only contribute the rate 0.
#[must_use]
pub fn rates_v2<B: ByteSource + ?Sized>(b: &B, len: usize) -> RateSet {
    let len = len.min(b.len());
    let declared = usize::from(range_count(b));
    let avail = len.saturating_sub(2) / 12;
    let mut s = RateSet::EMPTY;
    let mut total = 0u32;
    for i in 0..declared.min(avail) {
        let base = 2 + 12 * i;
        let min = b.u32_at(base);
        let max = b.u32_at(base + 4);
        let res = b.u32_at(base + 8);
        if max.cast_signed() < 0 || min.cast_signed() < 0 || res.cast_signed() < 0 || max < min {
            continue;
        }
        if res == 1 {
            return RateSet::continuous(min, max);
        }
        if max == 0 {
            continue;
        }
        let mut r = RateRange { min, max, res };
        let room = MAX_NR_RATES - total;
        if r.count() >= room {
            // Keep the first `room` rates.
            if r.res != 0 {
                r.max = r.min + (room - 1) * r.res;
            }
            s.push(r);
            return s;
        }
        total += r.count();
        s.push(r);
    }
    s
}

/// Encode a layout-3 range block (for models and tests): `out` gets
/// `2 + 12 n` bytes.
pub fn encode_ranges(ranges: &[RateRange], out: &mut [u8]) -> usize {
    let n = ranges.len().min((out.len().saturating_sub(2)) / 12);
    out[..2].copy_from_slice(&(n as u16).to_le_bytes());
    for (i, r) in ranges.iter().take(n).enumerate() {
        let b = 2 + 12 * i;
        out[b..b + 4].copy_from_slice(&r.min.to_le_bytes());
        out[b + 4..b + 8].copy_from_slice(&r.max.to_le_bytes());
        out[b + 8..b + 12].copy_from_slice(&r.res.to_le_bytes());
    }
    range_block_len(n as u16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    #[test]
    #[allow(clippy::many_single_char_names)]
    fn qemu_style_format() {
        // Type I, 2 channels, 2-byte subframes, 16 bits, one rate 48000.
        let f = [11u8, 0x24, 2, 1, 2, 2, 16, 1, 0x80, 0xbb, 0];
        let t = FormatType::parse(&f[..], Uac::V1).unwrap();
        assert_eq!(
            (
                t.format_type,
                t.nr_channels,
                t.subframe_size,
                t.bit_resolution
            ),
            (1, 2, 2, 16)
        );
        let r = rates_v1(&f[..], t.rates_offset_v1()).unwrap();
        assert_eq!(r.ranges(), &[RateRange::single(48000)]);
        assert_eq!((r.min(), r.max(), r.count()), (Some(48000), Some(48000), 1));
        assert!(r.contains(48000) && !r.contains(44100));
        // Continuous 8k..48k.
        let c = [14u8, 0x24, 2, 1, 2, 2, 16, 0, 0x40, 0x1f, 0, 0x80, 0xbb, 0];
        let r = rates_v1(&c[..], 7).unwrap();
        assert!(r.continuous && r.contains(22050) && !r.contains(96000));
        // A table longer than the descriptor: invalid.
        assert!(rates_v1(&f[..10], 7).is_none());
        // All rates zero.
        assert!(rates_v1(&[11u8, 0x24, 2, 1, 2, 2, 16, 1, 0, 0, 0][..], 7).is_none());
        let a = [7u8, 0x24, 1, 1, 1, 1, 0];
        let g = AsGeneral::parse(&a[..], Uac::V1).unwrap();
        assert_eq!((g.terminal_link, g.delay, g.formats), (1, 1, 1));
        let e = [7u8, 0x25, 1, 1, 0, 0, 0];
        let ep = IsoEndpoint::parse(&e[..], Uac::V1).unwrap();
        assert_eq!(ep.v1_attributes(Uac::V1), ep_attr::SAMPLE_RATE);
    }

    #[test]
    fn uac2_ranges() {
        let mut buf = [0u8; 2 + 12 * 3];
        let ranges = [
            RateRange::single(44100),
            RateRange {
                min: 48000,
                max: 192_000,
                res: 48000,
            },
            RateRange {
                min: 5,
                max: 4,
                res: 0,
            },
        ];
        assert_eq!(encode_ranges(&ranges, &mut buf), 38);
        let s = rates_v2(&buf[..], 38);
        assert_eq!(s.ranges().len(), 2);
        assert_eq!(s.count(), 5);
        assert_eq!((s.min(), s.max()), (Some(44100), Some(192_000)));
        assert!(s.contains(96000) && s.contains(144_000) && !s.contains(100_000));
        // res == 1: continuous, the parse stops.
        encode_ranges(
            &[RateRange {
                min: 8000,
                max: 96000,
                res: 1,
            }],
            &mut buf,
        );
        let s = rates_v2(&buf[..], 14);
        assert!(s.continuous && s.contains(11025) && s.count() == 0);
        // Capped at MAX_NR_RATES.
        encode_ranges(
            &[RateRange {
                min: 1000,
                max: 1_000_000,
                res: 1 << 2,
            }],
            &mut buf,
        );
        assert_eq!(rates_v2(&buf[..], 14).count(), MAX_NR_RATES);
    }

    proptest! {
        /// Every AS/endpoint parser is total on arbitrary bytes.
        #[test]
        fn parsers_total(bytes in proptest::collection::vec(any::<u8>(), 0..48), off in 0usize..12) {
            let b = &bytes[..];
            for uac in [Uac::V1, Uac::V2] {
                let _ = AsGeneral::parse(b, uac);
                let _ = FormatType::parse(b, uac);
                let _ = IsoEndpoint::parse(b, uac);
            }
            if let Some(s) = rates_v1(b, off) {
                prop_assert!(!s.is_empty());
                // A continuous range may be inverted (Linux keeps it; nothing matches it).
                prop_assert!(s.continuous || s.min() <= s.max());
            }
            let s = rates_v2(b, b.len());
            prop_assert!(s.count() <= MAX_NR_RATES);
        }

        /// The UAC2 range block round-trips and the decoded set agrees with
        /// a brute-force expansion of Linux's loop.
        #[test]
        fn rates_v2_matches_linux_loop(rs in proptest::collection::vec((1u32..5000, 0u32..3000, 0u32..700), 0..6)) {
            let ranges: Vec<RateRange> = rs.iter().map(|&(min, span, res)| RateRange { min, max: min + span, res }).collect();
            let mut buf = vec![0u8; range_block_len(ranges.len() as u16)];
            let n = encode_ranges(&ranges, &mut buf);
            let s = rates_v2(&buf[..], n);
            // Linux: walk triplets; res == 1 -> continuous.
            let mut table = Vec::new();
            let mut cont = None;
            for r in &ranges {
                if r.res == 1 { cont = Some((r.min, r.max)); break; }
                let mut rate = r.min;
                while rate <= r.max {
                    table.push(rate);
                    if r.res == 0 { break; }
                    rate += r.res;
                }
            }
            if let Some((lo, hi)) = cont {
                prop_assert!(s.continuous);
                prop_assert_eq!((s.min(), s.max()), (Some(lo), Some(hi)));
            } else {
                table.truncate(MAX_NR_RATES as usize);
                prop_assert_eq!(s.count() as usize, table.len());
                for &r in &table { prop_assert!(s.contains(r)); }
                prop_assert_eq!(s.max(), table.iter().copied().max());
                prop_assert_eq!(s.min(), table.iter().copied().min());
            }
        }

        /// Endpoint descriptors round-trip in both forms.
        #[test]
        fn iso_endpoint_roundtrip(a: u8, c: u8, u: u8, d: u16) {
            let v1 = IsoEndpoint { attributes: a, controls: 0, lock_delay_units: u, lock_delay: d };
            prop_assert_eq!(IsoEndpoint::parse(&v1.to_bytes(Uac::V1)[..7], Uac::V1), Some(v1));
            let v2 = IsoEndpoint { attributes: a, controls: c, lock_delay_units: u, lock_delay: d };
            prop_assert_eq!(IsoEndpoint::parse(&v2.to_bytes(Uac::V2)[..], Uac::V2), Some(v2));
        }
    }
}
