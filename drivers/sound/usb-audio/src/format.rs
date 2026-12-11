//! What one altsetting of an AudioStreaming interface carries (Linux
//! `struct audioformat`) and the pure decisions around it: the PCM formats
//! of a format type descriptor (`parse_audio_format_i_type`), Linux's
//! per-device rate fix-ups (`parse_audio_format_rates_v1`), the data
//! interval and payload size of the endpoint, the sync endpoint
//! (`snd_usb_audioformat_set_sync_ep`) and the best match for a request
//! (`find_format`).

use hw::flags;
use usb::wire::ch9::{EndpointDescriptor, Speed, SsEndpointCompanion};

use crate::wire::Uac;
use crate::wire::stream::{
    FORMAT_TYPE_I, FORMAT_TYPE_II, FORMAT_TYPE_III, RateRange, RateSet,
    UAC2_FORMAT_TYPE_I_RAW_DATA, tag,
};

flags! {
    /// PCM sample formats, bit-compatible with ALSA's
    /// `SNDRV_PCM_FMTBIT_*` (`1 << SNDRV_PCM_FORMAT_*`).
    pub struct PcmFormats(u64) {
        /// Signed 8-bit.
        S8 = 0, "SNDRV_PCM_FORMAT_S8";
        /// Unsigned 8-bit.
        U8 = 1, "SNDRV_PCM_FORMAT_U8";
        /// Signed 16-bit little-endian.
        S16_LE = 2, "SNDRV_PCM_FORMAT_S16_LE";
        /// Signed 16-bit big-endian.
        S16_BE = 3, "SNDRV_PCM_FORMAT_S16_BE";
        /// Signed 32-bit little-endian.
        S32_LE = 10, "SNDRV_PCM_FORMAT_S32_LE";
        /// IEEE float little-endian.
        FLOAT_LE = 14, "SNDRV_PCM_FORMAT_FLOAT_LE";
        /// mu-law.
        MU_LAW = 20, "SNDRV_PCM_FORMAT_MU_LAW";
        /// A-law.
        A_LAW = 21, "SNDRV_PCM_FORMAT_A_LAW";
        /// MPEG (type II).
        MPEG = 23, "SNDRV_PCM_FORMAT_MPEG";
        /// Raw data (UAC2 `RAW_DATA`).
        SPECIAL = 31, "SNDRV_PCM_FORMAT_SPECIAL";
        /// Signed 24-bit in 3 bytes, little-endian.
        S24_3LE = 32, "SNDRV_PCM_FORMAT_S24_3LE";
        /// Signed 24-bit in 3 bytes, big-endian.
        S24_3BE = 33, "SNDRV_PCM_FORMAT_S24_3BE";
    }
}

impl PcmFormats {
    /// Bytes per sample of a single format (`snd_pcm_format_physical_width / 8`).
    #[must_use]
    pub const fn sample_bytes(self) -> Option<u32> {
        match self.0 {
            x if x == Self::S8.0
                || x == Self::U8.0
                || x == Self::MU_LAW.0
                || x == Self::A_LAW.0 =>
            {
                Some(1)
            }
            x if x == Self::S16_LE.0 || x == Self::S16_BE.0 => Some(2),
            x if x == Self::S24_3LE.0 || x == Self::S24_3BE.0 => Some(3),
            x if x == Self::S32_LE.0 || x == Self::FLOAT_LE.0 => Some(4),
            _ => None,
        }
    }
}

/// Stream direction (`SNDRV_PCM_STREAM_PLAYBACK` / `_CAPTURE`), from the
/// data endpoint's direction bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// Host to device (OUT endpoint).
    Playback,
    /// Device to host (IN endpoint).
    Capture,
}

impl Direction {
    /// From an endpoint address.
    #[must_use]
    pub const fn of_endpoint(address: u8) -> Self {
        if address & 0x80 != 0 {
            Self::Capture
        } else {
            Self::Playback
        }
    }
}

/// Endpoint synchronisation type (bmAttributes bits 3:2, `USB_ENDPOINT_SYNC_*`).
pub mod sync {
    /// Mask.
    pub const MASK: u8 = 0x0c;
    /// No synchronisation.
    pub const NONE: u8 = 0x00;
    /// Asynchronous.
    pub const ASYNC: u8 = 0x04;
    /// Adaptive.
    pub const ADAPTIVE: u8 = 0x08;
    /// Synchronous.
    pub const SYNC: u8 = 0x0c;
    /// Usage mask (bits 5:4, `USB_ENDPOINT_USAGE_MASK`).
    pub const USAGE_MASK: u8 = 0x30;
    /// Implicit feedback data endpoint (`USB_ENDPOINT_USAGE_IMPLICIT_FB`).
    pub const USAGE_IMPLICIT_FB: u8 = 0x20;
    /// Feedback endpoint (`USB_ENDPOINT_USAGE_FEEDBACK`).
    pub const USAGE_FEEDBACK: u8 = 0x10;
}

/// A USB vendor/product pair (Linux `chip->usb_id`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct UsbId {
    /// idVendor.
    pub vendor: u16,
    /// idProduct.
    pub product: u16,
}

impl UsbId {
    /// `USB_ID(v, p)`.
    #[must_use]
    pub const fn new(vendor: u16, product: u16) -> Self {
        Self { vendor, product }
    }
    const fn is(self, v: u16, p: u16) -> bool {
        self.vendor == v && self.product == p
    }
}

/// The sync (feedback) endpoint of a format (`fmt->sync_ep` and what
/// `endpoint_set_syncinterval` derives from its descriptor).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SyncInfo {
    /// Its address.
    pub endpoint: u8,
    /// Its bmAttributes.
    pub attributes: u8,
    /// `ep->syncinterval`: log2 of the packets between feedback values.
    pub interval: u8,
    /// `ep->syncmaxsize` (wMaxPacketSize).
    pub max_size: u16,
    /// It is a data endpoint whose packet sizes are the feedback
    /// (`fmt->implicit_fb`).
    pub implicit: bool,
}

/// One playable or recordable altsetting (Linux `struct audioformat`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AudioFormat {
    /// Release of the class.
    pub uac: Uac,
    /// AudioStreaming interface number.
    pub interface: u8,
    /// bAlternateSetting.
    pub altsetting: u8,
    /// Playback or capture.
    pub direction: Direction,
    /// Data endpoint address.
    pub endpoint: u8,
    /// Data endpoint bmAttributes (`fmt->ep_attr`).
    pub ep_attr: u8,
    /// Data endpoint bInterval as fixed up by the core.
    pub ep_interval: u8,
    /// `fmt->datainterval`: log2 of the (micro)frames per packet.
    pub datainterval: u8,
    /// `fmt->maxpacksize`: bytes per service interval.
    pub maxpacksize: u32,
    /// `fmt->attributes`: the class endpoint attributes in UAC1 terms
    /// (`ep_attr::SAMPLE_RATE`, `PITCH_CONTROL`, `FILL_MAX`).
    pub attributes: u8,
    /// bFormatType.
    pub fmt_type: u8,
    /// Sample formats.
    pub formats: PcmFormats,
    /// Valid bits per sample (`fmt->fmt_bits`).
    pub fmt_bits: u8,
    /// Bytes per sample slot (`fmt->fmt_sz`).
    pub fmt_sz: u8,
    /// Channels.
    pub channels: u8,
    /// Channel configuration (spatial locations).
    pub channel_config: u32,
    /// Type II: samples per frame (`fmt->frame_size`).
    pub frame_size: u16,
    /// UAC2: the clock entity the terminal names (`fmt->clock`).
    pub clock: u8,
    /// Sample rates.
    pub rates: RateSet,
    /// UAC2 rates not read yet (they come from the clock's GET_RANGE).
    pub rates_pending: bool,
    /// The sync endpoint, if any.
    pub sync: Option<SyncInfo>,
    /// UAC2 raw-data capable (`fmt->dsd_raw`).
    pub dsd_raw: bool,
}

impl AudioFormat {
    /// Bytes per audio frame for a format in this altsetting.
    #[must_use]
    pub const fn frame_bytes(&self) -> u32 {
        self.channels as u32 * self.fmt_sz as u32
    }
    /// Linux `fmt->rate_max`.
    #[must_use]
    pub fn rate_max(&self) -> Option<u32> {
        self.rates.max()
    }
}

/// Linux's Edirol SD-90 / Roland SC-D70 ids (24 bits in 2 bytes → 3).
const SAMPLE_BYTES_FIX: [UsbId; 2] = [UsbId::new(0x0582, 0x0016), UsbId::new(0x0582, 0x000c)];

/// `parse_audio_format_i_type`: the PCM formats a type I format tag
/// (UAC1 `wFormatTag`) or bmFormats (UAC2) and the slot size describe.
/// Returns the formats and whether the altsetting is raw-data capable.
/// The DSD and big-endian device tables (`snd_usb_interface_dsd_format_quirks`,
/// `snd_usb_is_big_endian_format`) are not applied.
#[must_use]
pub const fn type_i_formats(
    uac: Uac,
    format: u32,
    sample_bytes: u8,
    sample_width: u8,
    id: UsbId,
) -> (PcmFormats, bool) {
    let mut pcm = 0u64;
    let mut raw = false;
    let mut bits: u64 = match uac {
        Uac::V1 => {
            // "invalid format type ... processed as PCM".
            let f = if format >= 64 {
                tag::PCM as u32
            } else {
                format
            };
            1u64 << f
        }
        Uac::V2 => {
            let mut f = format;
            if f & UAC2_FORMAT_TYPE_I_RAW_DATA != 0 {
                pcm |= PcmFormats::SPECIAL.0;
                raw = true;
                f &= !UAC2_FORMAT_TYPE_I_RAW_DATA;
            }
            (f as u64) << 1
        }
    };
    if pcm == 0 && (bits == 0 || bits == 1 << tag::TYPE_I_UNDEFINED) {
        // "format type 0 is detected, processed as PCM".
        bits = 1 << tag::PCM;
    }
    if bits & (1 << tag::PCM) != 0 {
        let mut sb = sample_bytes;
        if (id.is(SAMPLE_BYTES_FIX[0].vendor, SAMPLE_BYTES_FIX[0].product)
            || id.is(SAMPLE_BYTES_FIX[1].vendor, SAMPLE_BYTES_FIX[1].product))
            && sample_width == 24
            && sb == 2
        {
            sb = 3;
        }
        pcm |= match sb {
            1 => PcmFormats::S8.0,
            2 => PcmFormats::S16_LE.0,
            3 => PcmFormats::S24_3LE.0,
            4 => PcmFormats::S32_LE.0,
            _ => 0,
        };
    }
    if bits & (1 << tag::PCM8) != 0 {
        // Dallas DS4201 advertises U8 but means S8.
        pcm |= if id.is(0x04fa, 0x4201) {
            PcmFormats::S8.0
        } else {
            PcmFormats::U8.0
        };
    }
    if bits & (1 << tag::IEEE_FLOAT) != 0 {
        pcm |= PcmFormats::FLOAT_LE.0;
    }
    if bits & (1 << tag::ALAW) != 0 {
        pcm |= PcmFormats::A_LAW.0;
    }
    if bits & (1 << tag::MULAW) != 0 {
        pcm |= PcmFormats::MU_LAW.0;
    }
    (PcmFormats(pcm), raw)
}

/// `parse_audio_format_ii`'s format: AC-3 is carried as U8, everything
/// else as MPEG.
#[must_use]
pub const fn type_ii_formats(format: u32) -> PcmFormats {
    if format == tag::AC3 as u32 {
        PcmFormats::U8
    } else {
        PcmFormats::MPEG
    }
}

/// `parse_audio_format_i` for type III: IEC 61937 carried as S16_LE.
pub const TYPE_III_FORMATS: PcmFormats = PcmFormats::S16_LE;

/// The per-device fix-ups of `parse_audio_format_rates_v1`: C-Media
/// CM6501 (and kin) mislabel their 96 kHz altsetting 5 as 48 kHz, the
/// Creative VF0420/VF0470 report 16 kHz for 8 kHz, and the Jabra Evolve 65
/// is fixed to 48 kHz unless it lists exactly one rate.
pub fn fixup_rates_v1(rates: &mut RateSet, id: UsbId, altsetting: u8, maxpacksize: u32) {
    let single = !rates.continuous && rates.count() == 1;
    let cmedia = id.is(0x0d8c, 0x0201)
        || id.is(0x0d8c, 0x0102)
        || id.is(0x0d8c, 0x0078)
        || id.is(0x0ccd, 0x00b1);
    let creative = id.is(0x041e, 0x4064) || id.is(0x041e, 0x4068);
    for r in rates.ranges_mut() {
        if r.res != 0 {
            continue;
        }
        if r.min == 48000 && single && cmedia && altsetting == 5 && maxpacksize == 392 {
            *r = RateRange::single(96000);
        }
        if r.min == 16000 && creative {
            *r = RateRange::single(8000);
        }
    }
    if (id.is(0x0b0e, 0x030b) || id.is(0x0b0e, 0x030c)) && rates.count() != 1 {
        *rates = RateSet::EMPTY;
        rates.push(RateRange::single(48000));
    }
}

/// The Line6 Helix family and the Rode Rodecaster Pro do not answer the
/// UAC2 GET_RANGE; Linux gives them a fixed 48 kHz
/// (`line6_parse_audio_format_rates_quirk`).
#[must_use]
pub const fn fixed_rate_without_range(id: UsbId) -> Option<u32> {
    if id.vendor == 0x0e41 {
        match id.product {
            0x4241 | 0x4242 | 0x4244 | 0x4246 | 0x4253 | 0x4247 | 0x4248 | 0x4249 | 0x424a
            | 0x424b => return Some(48000),
            _ => {}
        }
    }
    if id.is(0x19f7, 0x0011) {
        return Some(48000);
    }
    None
}

/// The Creative Extigy / Audigy 2 NX / ZS accept only a 48 kHz- or
/// 96 kHz-only type I altsetting (`snd_usb_parse_audio_format`'s hack).
#[must_use]
pub fn extigy_rejects(id: UsbId, fmt_type: u8, rates: &RateSet) -> bool {
    if !(id.is(0x041e, 0x3000) || id.is(0x041e, 0x3020) || id.is(0x041e, 0x3061)) {
        return false;
    }
    let only = |r: u32| !rates.continuous && rates.count() == 1 && rates.contains(r);
    fmt_type == FORMAT_TYPE_I && !only(48000) && !only(96000)
}

/// Is `fmt_type` a format type this driver parses (I, II, III)?
#[must_use]
pub const fn known_format_type(fmt_type: u8) -> bool {
    matches!(fmt_type, FORMAT_TYPE_I | FORMAT_TYPE_II | FORMAT_TYPE_III)
}

/// `snd_usb_parse_datainterval`: at high speed and above, a bInterval of
/// 1..=4 gives `bInterval - 1`; everything else 0.
#[must_use]
pub const fn datainterval(speed: Speed, b_interval: u8) -> u8 {
    match speed {
        Speed::High | Speed::Super | Speed::SuperPlus if b_interval >= 1 && b_interval <= 4 => {
            b_interval - 1
        }
        _ => 0,
    }
}

/// `usb_endpoint_max_periodic_payload`: bytes per service interval of a
/// periodic endpoint: the companion's wBytesPerInterval at SuperSpeed,
/// `maxp * (mult + 1)` at high speed, `maxp` otherwise.
#[must_use]
pub const fn max_periodic_payload(
    speed: Speed,
    desc: &EndpointDescriptor,
    companion: Option<SsEndpointCompanion>,
) -> u32 {
    match speed {
        Speed::Super | Speed::SuperPlus => match companion {
            Some(c) => c.bytes_per_interval as u32,
            None => desc.maxp() as u32,
        },
        Speed::High => desc.maxp() as u32 * desc.maxp_mult() as u32,
        _ => desc.maxp() as u32,
    }
}

/// `endpoint_set_syncinterval`: bRefresh when the 9-byte descriptor has
/// one in 1..=9; 1 at full speed; `bInterval - 1` when that is 1..=16; 3
/// otherwise.
#[must_use]
pub const fn syncinterval(speed: Speed, b_length: u8, b_refresh: u8, b_interval: u8) -> u8 {
    if b_length >= crate::wire::DT_ENDPOINT_AUDIO_SIZE && b_refresh >= 1 && b_refresh <= 9 {
        b_refresh
    } else if matches!(speed, Speed::Full | Speed::Low) {
        1
    } else if b_interval >= 1 && b_interval <= 16 {
        b_interval - 1
    } else {
        3
    }
}

/// The raw fields of an endpoint descriptor the core's parsed form drops.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RawEndpoint {
    /// bLength (7, or 9 for the audio form).
    pub length: u8,
    /// bRefresh (audio form only).
    pub refresh: u8,
    /// bSynchAddress (audio form only).
    pub synch_address: u8,
}

/// Why a sync endpoint was refused (`snd_usb_audioformat_set_sync_ep`'s
/// "invalid sync pipe").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncError {
    /// The second endpoint is not isochronous, or names a sync address of
    /// its own.
    NotIsochronous,
    /// The data endpoint's bSynchAddress names another endpoint.
    AddressMismatch,
}

impl core::fmt::Display for SyncError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NotIsochronous => "second endpoint is not a plain isochronous endpoint",
            Self::AddressMismatch => "bSynchAddress names another endpoint",
        })
    }
}

/// The generic part of `snd_usb_audioformat_set_sync_ep` (the implicit
/// feedback device tables of `implicit.c` are not applied): an
/// asynchronous playback or adaptive capture data endpoint with a second
/// endpoint in its altsetting gets that endpoint as its sync endpoint.
/// `Ok(None)` when no sync endpoint applies or (for an illegal SYNC_NONE
/// playback endpoint) when the second endpoint is unusable.
pub fn select_sync(
    data: (&EndpointDescriptor, RawEndpoint),
    second: Option<(&EndpointDescriptor, RawEndpoint)>,
    speed: Speed,
) -> Result<Option<SyncInfo>, SyncError> {
    let Some((sd, sraw)) = second else {
        return Ok(None);
    };
    let (dd, draw) = data;
    let is_playback = !dd.is_in();
    let attr = dd.attributes & sync::MASK;
    if (is_playback && (attr == sync::SYNC || attr == sync::ADAPTIVE))
        || (!is_playback && attr != sync::ADAPTIVE)
    {
        return Ok(None);
    }
    let lenient = is_playback && attr == sync::NONE;
    if sd.attributes & 3 != 1
        || (sraw.length >= crate::wire::DT_ENDPOINT_AUDIO_SIZE && sraw.synch_address != 0)
    {
        return if lenient {
            Ok(None)
        } else {
            Err(SyncError::NotIsochronous)
        };
    }
    let ep = sd.address;
    if draw.length >= crate::wire::DT_ENDPOINT_AUDIO_SIZE
        && draw.synch_address != 0
        && ((is_playback && ep != draw.synch_address | 0x80)
            || (!is_playback && ep != draw.synch_address & !0x80))
    {
        return if lenient {
            Ok(None)
        } else {
            Err(SyncError::AddressMismatch)
        };
    }
    Ok(Some(SyncInfo {
        endpoint: ep,
        attributes: sd.attributes,
        interval: syncinterval(speed, sraw.length, sraw.refresh, sd.interval),
        max_size: sd.max_packet_size,
        implicit: sd.attributes & sync::USAGE_MASK == sync::USAGE_IMPLICIT_FB,
    }))
}

/// What a stream asks for (`snd_pcm_hw_params` reduced to what
/// `find_format` reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Request {
    /// Direction.
    pub direction: Direction,
    /// Sample format (one member of [`PcmFormats`]).
    pub format: PcmFormats,
    /// Frames per second.
    pub rate: u32,
    /// Channels.
    pub channels: u8,
}

/// Linux `find_format` (`strict_match` = true, as `find_substream_format`
/// calls it): among the formats of the request's direction that carry the
/// format and channel count and support the rate, prefer one whose sync
/// type is not asynchronous playback or adaptive capture when the other
/// kind also matches, then the largest wMaxPacketSize. Returns the index
/// into `formats`.
#[must_use]
pub fn find_format(formats: &[AudioFormat], req: &Request) -> Option<usize> {
    let mut found: Option<usize> = None;
    let mut cur_attr = 0u8;
    let avoid = |attr: u8| match req.direction {
        Direction::Playback => attr == sync::ASYNC,
        Direction::Capture => attr == sync::ADAPTIVE,
    };
    for (i, fp) in formats.iter().enumerate() {
        if fp.direction != req.direction
            || !fp.formats.contains(req.format)
            || req.format.0 == 0
            || fp.channels != req.channels
            || !fp.rates.contains(req.rate)
        {
            continue;
        }
        let attr = fp.ep_attr & sync::MASK;
        let Some(f) = found else {
            found = Some(i);
            cur_attr = attr;
            continue;
        };
        if attr != cur_attr {
            if avoid(attr) {
                continue;
            }
            if avoid(cur_attr) {
                found = Some(i);
                cur_attr = attr;
                continue;
            }
        }
        if fp.maxpacksize > formats[f].maxpacksize {
            found = Some(i);
            cur_attr = attr;
        }
    }
    found
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    pub(crate) fn fmt(dir: Direction, alt: u8, maxp: u32, attr: u8, rates: &[u32]) -> AudioFormat {
        let mut r = RateSet::EMPTY;
        for &x in rates {
            r.push(RateRange::single(x));
        }
        AudioFormat {
            uac: Uac::V1,
            interface: 1,
            altsetting: alt,
            direction: dir,
            endpoint: if dir == Direction::Capture {
                0x81
            } else {
                0x01
            },
            ep_attr: 1 | attr,
            ep_interval: 1,
            datainterval: 0,
            maxpacksize: maxp,
            attributes: 0,
            fmt_type: FORMAT_TYPE_I,
            formats: PcmFormats::S16_LE,
            fmt_bits: 16,
            fmt_sz: 2,
            channels: 2,
            channel_config: 3,
            frame_size: 0,
            clock: 0,
            rates: r,
            rates_pending: false,
            sync: None,
            dsd_raw: false,
        }
    }

    #[test]
    fn type_i() {
        let id = UsbId::default();
        assert_eq!(
            type_i_formats(Uac::V1, 1, 2, 16, id),
            (PcmFormats::S16_LE, false)
        );
        // Format tag 0 is PCM; tags >= 64 are PCM.
        assert_eq!(type_i_formats(Uac::V1, 0, 3, 24, id).0, PcmFormats::S24_3LE);
        assert_eq!(
            type_i_formats(Uac::V1, 200, 4, 32, id).0,
            PcmFormats::S32_LE
        );
        // UAC2 bmFormats bit 0 is PCM; RAW_DATA is SPECIAL.
        assert_eq!(type_i_formats(Uac::V2, 1, 4, 24, id).0, PcmFormats::S32_LE);
        let (f, raw) = type_i_formats(Uac::V2, 1 | 1 << 31, 4, 32, id);
        assert!(raw && f.contains(PcmFormats::SPECIAL) && f.contains(PcmFormats::S32_LE));
        assert_eq!(
            type_i_formats(Uac::V2, 1 << 2, 1, 8, id).0,
            PcmFormats::FLOAT_LE
        );
        // SD-90: 24 bits in 2 bytes is S24_3LE.
        assert_eq!(
            type_i_formats(Uac::V1, 1, 2, 24, UsbId::new(0x0582, 0x0016)).0,
            PcmFormats::S24_3LE
        );
        assert_eq!(
            type_i_formats(Uac::V1, 2, 1, 8, UsbId::new(0x04fa, 0x4201)).0,
            PcmFormats::S8
        );
        assert_eq!(type_ii_formats(0x1002), PcmFormats::U8);
        assert_eq!(PcmFormats::S24_3LE.sample_bytes(), Some(3));
    }

    #[test]
    fn rate_fixups() {
        let mut r = RateSet::EMPTY;
        r.push(RateRange::single(48000));
        fixup_rates_v1(&mut r, UsbId::new(0x0d8c, 0x0201), 5, 392);
        assert!(r.contains(96000) && !r.contains(48000));
        let mut r = RateSet::continuous(8000, 48000);
        fixup_rates_v1(&mut r, UsbId::new(0x0b0e, 0x030b), 1, 192);
        assert!(!r.continuous && r.contains(48000) && r.count() == 1);
        assert_eq!(
            fixed_rate_without_range(UsbId::new(0x0e41, 0x4246)),
            Some(48000)
        );
        assert!(extigy_rejects(
            UsbId::new(0x041e, 0x3000),
            1,
            &RateSet::continuous(1, 2)
        ));
    }

    #[test]
    fn intervals() {
        assert_eq!(datainterval(Speed::High, 1), 0);
        assert_eq!(datainterval(Speed::High, 4), 3);
        assert_eq!(datainterval(Speed::High, 5), 0);
        assert_eq!(datainterval(Speed::Full, 1), 0);
        assert_eq!(syncinterval(Speed::Full, 9, 5, 1), 5);
        assert_eq!(syncinterval(Speed::Full, 7, 5, 1), 1);
        assert_eq!(syncinterval(Speed::High, 7, 0, 4), 3);
        assert_eq!(syncinterval(Speed::High, 7, 0, 0), 3);
        let ep = EndpointDescriptor {
            address: 1,
            attributes: 5,
            max_packet_size: 0x1000 | 0xc8,
            interval: 1,
        };
        assert_eq!(max_periodic_payload(Speed::High, &ep, None), 600);
        assert_eq!(max_periodic_payload(Speed::Full, &ep, None), 200);
    }

    #[test]
    fn sync_endpoint_selection() {
        let data = EndpointDescriptor {
            address: 0x01,
            attributes: 0x05,
            max_packet_size: 200,
            interval: 1,
        };
        let fb = EndpointDescriptor {
            address: 0x81,
            attributes: 0x11,
            max_packet_size: 4,
            interval: 4,
        };
        let raw9 = |s| RawEndpoint {
            length: 9,
            refresh: 0,
            synch_address: s,
        };
        let s = select_sync((&data, raw9(0x81)), Some((&fb, raw9(0))), Speed::High)
            .unwrap()
            .unwrap();
        assert_eq!(
            (s.endpoint, s.interval, s.max_size, s.implicit),
            (0x81, 3, 4, false)
        );
        // bSynchAddress names another endpoint.
        assert_eq!(
            select_sync((&data, raw9(0x82)), Some((&fb, raw9(0))), Speed::High),
            Err(SyncError::AddressMismatch)
        );
        // Adaptive playback has none.
        let adaptive = EndpointDescriptor {
            attributes: 0x09,
            ..data
        };
        assert_eq!(
            select_sync((&adaptive, raw9(0)), Some((&fb, raw9(0))), Speed::High),
            Ok(None)
        );
        // SYNC_NONE playback with a bad second endpoint: tolerated.
        let none = EndpointDescriptor {
            attributes: 0x01,
            ..data
        };
        let bulk = EndpointDescriptor {
            attributes: 0x02,
            ..fb
        };
        assert_eq!(
            select_sync((&none, raw9(0)), Some((&bulk, raw9(0))), Speed::High),
            Ok(None)
        );
        assert_eq!(
            select_sync((&data, raw9(0)), Some((&bulk, raw9(0))), Speed::High),
            Err(SyncError::NotIsochronous)
        );
    }

    #[test]
    fn find_format_prefers_linux_order() {
        use crate::format::sync::{ADAPTIVE, ASYNC};
        let f = [
            fmt(Direction::Playback, 1, 192, ASYNC, &[48000]),
            fmt(Direction::Playback, 2, 100, ADAPTIVE, &[48000]),
            fmt(Direction::Playback, 3, 400, ADAPTIVE, &[44100, 48000]),
            fmt(Direction::Capture, 1, 400, ASYNC, &[48000]),
        ];
        let req = Request {
            direction: Direction::Playback,
            format: PcmFormats::S16_LE,
            rate: 48000,
            channels: 2,
        };
        // Async playback is avoided when adaptive also matches; then the larger packet.
        assert_eq!(find_format(&f, &req), Some(2));
        assert_eq!(find_format(&f, &Request { rate: 44100, ..req }), Some(2));
        assert_eq!(find_format(&f, &Request { rate: 32000, ..req }), None);
        assert_eq!(find_format(&f, &Request { channels: 1, ..req }), None);
        assert_eq!(
            find_format(
                &f,
                &Request {
                    direction: Direction::Capture,
                    ..req
                }
            ),
            Some(3)
        );
    }

    proptest! {
        /// `find_format` returns a candidate that matches the request, and
        /// one exists whenever any format matches.
        #[test]
        fn find_format_sound(spec in proptest::collection::vec((any::<bool>(), 0u32..4, 0u8..4, 1u8..3, prop::bool::ANY), 0..8),
                             rate_i in 0usize..3, ch in 1u8..3, playback: bool) {
            let rates = [44100u32, 48000, 96000];
            let mut v: Vec<AudioFormat> = Vec::new();
            for (i, &(dir, maxp, attr, chans, two)) in spec.iter().enumerate() {
                let d = if dir { Direction::Playback } else { Direction::Capture };
                let rs: &[u32] = if two { &rates[..2] } else { &rates[1..] };
                let mut f = fmt(d, i as u8, maxp * 100, attr << 2, rs);
                f.channels = chans;
                v.push(f);
            }
            let req = Request {
                direction: if playback { Direction::Playback } else { Direction::Capture },
                format: PcmFormats::S16_LE,
                rate: rates[rate_i],
                channels: ch,
            };
            let ok = |f: &AudioFormat| f.direction == req.direction && f.channels == req.channels && f.rates.contains(req.rate);
            match find_format(&v, &req) {
                Some(i) => prop_assert!(ok(&v[i])),
                None => prop_assert!(!v.iter().any(ok)),
            }
        }
    }
}
