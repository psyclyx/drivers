//! One VideoStreaming interface (`struct uvc_streaming`): Linux
//! `uvc_parse_streaming`, `uvc_parse_format` and `uvc_parse_frame` with
//! their fix-ups, the altsettings and the bandwidth each offers, and the
//! interface's negotiation state (the probe/commit control Linux keeps in
//! `stream->ctrl`, the current format and frame) and lifecycle.
//!
//! The format and frame tables have fixed capacity: up to
//! [`MAX_FORMATS`] formats and `F` frames (a const generic the caller
//! picks; Linux allocates exactly what the descriptors count).

use core::ops::Range;

use hw::ByteSource;
use usb::config::Configuration;
use usb::wire::ch9::{EndpointDescriptor, Speed, SsEndpointCompanion, max_periodic_payload};

use crate::error::{Protocol, Result};
use crate::function::VideoFunction;
use crate::quirks::UvcQuirks;
use crate::wire::probe::StreamingControl;
use crate::wire::vs::{
    self, ColorMatching, FormatDesc, FrameDesc, MAX_INTERVALS, StillImageFrame, StreamHeader,
};
use crate::wire::{DT_CS_INTERFACE, DescView, FourCc, Guid, SC_VIDEOSTREAMING, format_by_guid};

/// Formats a streaming interface keeps.
pub const MAX_FORMATS: usize = 8;
/// Altsettings a streaming interface keeps.
pub const MAX_ALTS: usize = 16;
/// Frames kept when the caller does not choose.
pub const DEFAULT_FRAMES: usize = 32;

/// A video format (`struct uvc_format`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// `bDescriptorSubtype` (`UVC_VS_FORMAT_*`).
    pub kind: u8,
    /// `bFormatIndex`.
    pub index: u8,
    /// The V4L2 pixel format.
    pub fourcc: FourCc,
    /// `guidFormat` (uncompressed and frame-based).
    pub guid: Option<Guid>,
    /// Bits per pixel (0 for compressed formats).
    pub bpp: u8,
    /// `UVC_FMT_FLAG_COMPRESSED`.
    pub compressed: bool,
    /// `UVC_FMT_FLAG_STREAM` (DV: no frames).
    pub stream: bool,
    /// `bDefaultFrameIndex`.
    pub default_frame: u8,
    /// The color matching descriptor (or Linux's default).
    pub color: ColorMatching,
    /// The still image frame descriptor after the frames.
    pub still: Option<StillImageFrame>,
    frames: (u8, u8),
}

/// A frame size (`struct uvc_frame`), after Linux's fix-ups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// `bFrameIndex`.
    pub index: u8,
    /// `bmCapabilities`.
    pub capabilities: u8,
    /// `wWidth` (times 2 under `FORCE_Y8`).
    pub width: u16,
    /// `wHeight`.
    pub height: u16,
    /// `dwMinBitRate`.
    pub min_bit_rate: u32,
    /// `dwMaxBitRate`.
    pub max_bit_rate: u32,
    /// `dwMaxVideoFrameBufferSize` (computed for uncompressed formats).
    pub max_buffer_size: u32,
    /// `bFrameIntervalType`: 0 continuous (`[min, max, step]`).
    pub interval_type: u8,
    /// `dwDefaultFrameInterval`, clamped to the intervals.
    pub default_interval: u32,
    /// Frame-based `dwBytesPerLine`.
    pub bytes_per_line: u32,
    intervals: [u32; MAX_INTERVALS],
    n_intervals: u8,
}

impl Frame {
    /// The intervals (100 ns units; zeros became 1): discrete values, or
    /// `[min, max, step]` when `interval_type == 0`.
    #[must_use]
    pub fn intervals(&self) -> &[u32] {
        &self.intervals[..usize::from(self.n_intervals)]
    }
}

const NO_FRAME: Frame = Frame {
    index: 0,
    capabilities: 0,
    width: 0,
    height: 0,
    min_bit_rate: 0,
    max_bit_rate: 0,
    max_buffer_size: 0,
    interval_type: 0,
    default_interval: 0,
    bytes_per_line: 0,
    intervals: [0; MAX_INTERVALS],
    n_intervals: 0,
};

const NO_FORMAT: Format = Format {
    kind: 0,
    index: 0,
    fourcc: FourCc(0),
    guid: None,
    bpp: 0,
    compressed: false,
    stream: false,
    default_frame: 0,
    color: ColorMatching::DEFAULT,
    still: None,
    frames: (0, 0),
};

/// One altsetting of the interface with the streaming endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AltSetting {
    /// `bAlternateSetting`.
    pub alt: u8,
    /// The endpoint.
    pub endpoint: EndpointDescriptor,
    /// Its SuperSpeed companion.
    pub companion: Option<SsEndpointCompanion>,
    /// `usb_endpoint_max_periodic_payload`: bytes per service interval.
    pub psize: u32,
}

/// What the parse dropped, counted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Skipped {
    /// Formats with an unknown GUID ("Unknown video format").
    pub unknown_formats: u16,
    /// MPEG-2 TS and stream-based formats ("not supported").
    pub unsupported_formats: u16,
    /// Formats past [`MAX_FORMATS`].
    pub format_overflow: u16,
    /// Frames past the capacity `F`.
    pub frame_overflow: u16,
    /// Frame intervals past [`MAX_INTERVALS`].
    pub interval_overflow: u16,
}

/// The interface's lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// Parsed; nothing sent.
    Parsed,
    /// `uvc_video_init` ran or a format was set: `ctrl` holds a probe the
    /// device accepted.
    Configured,
    /// Committed and the transfers may run.
    Streaming,
    /// Stopped (altsetting 0 or the endpoint's halt cleared).
    Stopped,
}

hw::staged! {
    State {
        Parsed => Attached,
        Configured => Configured,
        Streaming => Running,
        Stopped => Stopped,
    }
}

/// A VideoStreaming interface: descriptors, altsettings and negotiation
/// state. `F` is the frame table's capacity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Streaming<const F: usize = DEFAULT_FRAMES> {
    /// `bInterfaceNumber` (`stream->intfnum`).
    pub interface: u8,
    /// The input or output header.
    pub header: StreamHeader,
    formats: [Format; MAX_FORMATS],
    n_formats: u8,
    frames: [Frame; F],
    n_frames: u8,
    alts: [AltSetting; MAX_ALTS],
    n_alts: u8,
    /// `intf->num_altsetting` (1: a bulk interface).
    pub num_altsettings: u8,
    /// `stream->maxpsize`: the largest payload any altsetting moves per
    /// service interval.
    pub maxpsize: u32,
    /// The bus speed.
    pub speed: Speed,
    /// `dev->uvc_version`.
    pub uvc_version: u16,
    /// `dev->clock_frequency` (the 1.0 probe's `dwClockFrequency`).
    pub clock_frequency: u32,
    /// The current probe/commit values (`stream->ctrl`).
    pub ctrl: StreamingControl,
    /// Index of the default format (`stream->def_format`).
    pub def_format: usize,
    /// Index of the current format.
    pub cur_format: usize,
    /// Index of the current frame (into [`Streaming::frames_of`]).
    pub cur_frame: usize,
    /// Lifecycle.
    pub state: State,
    /// What the parse dropped.
    pub skipped: Skipped,
}

impl<const F: usize> Streaming<F> {
    /// `uvc_parse_streaming` for interface `ifnum` of `config`, a
    /// streaming interface of `function`. Touches nothing.
    pub fn parse<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        function: &VideoFunction,
        ifnum: u8,
        quirks: UvcQuirks,
    ) -> Result<Self> {
        let blob = config.raw();
        let alt0 = config
            .interface(ifnum, 0)
            .ok_or(Protocol::NoStreaming(ifnum))?;
        if alt0.desc.sub_class != SC_VIDEOSTREAMING {
            return Err(Protocol::NoStreaming(ifnum).into());
        }
        let mut range = alt0.extra.clone();
        // The Pico iMage has its class descriptors after the endpoints.
        if range.is_empty() {
            for ep in config.endpoints_of(ifnum, 0) {
                if ep.extra.len() > 2 && blob[ep.extra.start + 1] == DT_CS_INTERFACE {
                    range = ep.extra.clone();
                    break;
                }
            }
        }
        let mut s = Self {
            interface: ifnum,
            header: StreamHeader::default(),
            formats: [NO_FORMAT; MAX_FORMATS],
            n_formats: 0,
            frames: [NO_FRAME; F],
            n_frames: 0,
            alts: [AltSetting {
                alt: 0,
                endpoint: EndpointDescriptor::default(),
                companion: None,
                psize: 0,
            }; MAX_ALTS],
            n_alts: 0,
            num_altsettings: 0,
            maxpsize: 0,
            speed: function.speed,
            uvc_version: function.uvc_version,
            clock_frequency: function.clock_frequency,
            ctrl: StreamingControl::default(),
            def_format: 0,
            cur_format: 0,
            cur_frame: 0,
            state: State::Parsed,
            skipped: Skipped::default(),
        };
        s.parse_class(blob, range, quirks)?;
        // Every altsetting's bandwidth on the header's endpoint.
        for i in config
            .interfaces()
            .iter()
            .filter(|i| i.desc.interface_number == ifnum)
        {
            s.num_altsettings = s.num_altsettings.saturating_add(1);
            let alt = i.desc.alternate_setting;
            let Some(ep) = config
                .endpoints_of(ifnum, alt)
                .find(|e| e.desc.address == s.header.endpoint)
            else {
                continue;
            };
            let psize = max_periodic_payload(s.speed, &ep.desc, ep.companion);
            s.maxpsize = s.maxpsize.max(psize);
            if usize::from(s.n_alts) < MAX_ALTS {
                s.alts[usize::from(s.n_alts)] = AltSetting {
                    alt,
                    endpoint: ep.desc,
                    companion: ep.companion,
                    psize,
                };
                s.n_alts += 1;
            }
        }
        Ok(s)
    }

    fn parse_class<B: ByteSource + ?Sized>(
        &mut self,
        blob: &B,
        range: Range<usize>,
        quirks: UvcQuirks,
    ) -> Result<()> {
        let end = range.end.min(blob.len());
        let mut off = range.start;
        let left = |off: usize| end.saturating_sub(off);
        // Skip the standard interface descriptors.
        while left(off) > 2 && blob.u8_at(off + 1) != DT_CS_INTERFACE {
            let l = usize::from(blob.u8_at(off));
            if l == 0 {
                break;
            }
            off += l;
        }
        if left(off) <= 2 {
            return Err(Protocol::NoStreamingDescriptors(self.interface).into());
        }
        self.header = StreamHeader::parse(&DescView::span(blob, off, left(off)))
            .map_err(|vs::Bad(k)| Protocol::BadStreamingDescriptor(k))?;
        off += usize::from(blob.u8_at(off));
        // Count the formats (the allocation pass): none is an error.
        let mut count = 0;
        let mut o = off;
        while left(o) > 2 && blob.u8_at(o + 1) == DT_CS_INTERFACE {
            match blob.u8_at(o + 2) {
                vs::FORMAT_UNCOMPRESSED
                | vs::FORMAT_MJPEG
                | vs::FORMAT_FRAME_BASED
                | vs::FORMAT_DV => count += 1,
                vs::FORMAT_MPEG2TS | vs::FORMAT_STREAM_BASED => {
                    self.skipped.unsupported_formats += 1;
                }
                _ => {}
            }
            let l = usize::from(blob.u8_at(o));
            if l == 0 {
                break;
            }
            o += l;
        }
        if count == 0 {
            return Err(Protocol::NoFormats(self.interface).into());
        }
        // Parse the formats.
        while left(off) > 2 && blob.u8_at(off + 1) == DT_CS_INTERFACE {
            let l = usize::from(blob.u8_at(off));
            if l == 0 {
                return Err(Protocol::BadStreamingDescriptor(0).into());
            }
            match blob.u8_at(off + 2) {
                vs::FORMAT_UNCOMPRESSED
                | vs::FORMAT_MJPEG
                | vs::FORMAT_FRAME_BASED
                | vs::FORMAT_DV => {
                    let used = self.parse_format(blob, off, end, quirks)?;
                    if used > 0 {
                        off += used;
                        continue;
                    }
                }
                _ => {}
            }
            off += l;
        }
        Ok(())
    }

    /// `uvc_parse_format` at `off`: the bytes it consumed (format, frames,
    /// a still image frame, a color matching descriptor), 0 for a format
    /// skipped for its unknown GUID.
    fn parse_format<B: ByteSource + ?Sized>(
        &mut self,
        blob: &B,
        start: usize,
        end: usize,
        quirks: UvcQuirks,
    ) -> Result<usize> {
        let left = |off: usize| end.saturating_sub(off);
        let d = FormatDesc::parse(&DescView::span(blob, start, left(start)))
            .map_err(|vs::Bad(k)| Protocol::BadStreamingDescriptor(k))?;
        let mut width_multiplier = 1u16;
        let mut fmt = Format {
            kind: d.kind,
            index: d.index,
            guid: d.guid,
            default_frame: d.default_frame,
            ..NO_FORMAT
        };
        match d.kind {
            vs::FORMAT_UNCOMPRESSED | vs::FORMAT_FRAME_BASED => {
                let Some(fcc) = d.guid.as_ref().and_then(format_by_guid) else {
                    self.skipped.unknown_formats += 1;
                    return Ok(0);
                };
                fmt.fourcc = fcc;
                fmt.bpp = d.bpp;
                // Some devices report a format that doesn't match what
                // they really send.
                if quirks.contains(UvcQuirks::FORCE_Y8) && fmt.fourcc == FourCc::YUYV {
                    fmt.fourcc = FourCc::GREY;
                    fmt.bpp = 8;
                    width_multiplier = 2;
                }
                fmt.compressed = d.kind == vs::FORMAT_FRAME_BASED && d.variable_size;
            }
            vs::FORMAT_MJPEG => {
                fmt.fourcc = FourCc::MJPEG;
                fmt.compressed = true;
            }
            _ => {
                // DV: a dummy frame with a dummy interval.
                fmt.fourcc = FourCc::DV;
                fmt.compressed = true;
                fmt.stream = true;
            }
        }
        let first = self.n_frames;
        let mut off = start + usize::from(blob.u8_at(start));
        let ftype = vs::frame_subtype(d.kind);
        if d.kind == vs::FORMAT_DV {
            let mut dummy = NO_FRAME;
            dummy.interval_type = 1;
            dummy.default_interval = 1;
            dummy.intervals[0] = 1;
            dummy.n_intervals = 1;
            self.push_frame(dummy);
        }
        if ftype != 0 {
            while left(off) > 2
                && blob.u8_at(off + 1) == DT_CS_INTERFACE
                && blob.u8_at(off + 2) == ftype
            {
                let raw = FrameDesc::parse(&DescView::span(blob, off, left(off)))
                    .map_err(|vs::Bad(k)| Protocol::BadStreamingDescriptor(k))?;
                if raw.length == 0 {
                    return Err(Protocol::BadStreamingDescriptor(ftype).into());
                }
                let frame = self.fix_frame(&fmt, &raw, width_multiplier, quirks);
                self.push_frame(frame);
                off += usize::from(raw.length);
            }
        }
        if left(off) > 2
            && blob.u8_at(off + 1) == DT_CS_INTERFACE
            && blob.u8_at(off + 2) == vs::STILL_IMAGE_FRAME
        {
            fmt.still = StillImageFrame::parse(&DescView::at(blob, off));
            off += usize::from(blob.u8_at(off)).max(1);
        }
        if left(off) > 2
            && blob.u8_at(off + 1) == DT_CS_INTERFACE
            && blob.u8_at(off + 2) == vs::COLORFORMAT
        {
            fmt.color = ColorMatching::parse(&DescView::span(blob, off, left(off)))
                .map_err(|vs::Bad(k)| Protocol::BadStreamingDescriptor(k))?;
            off += usize::from(blob.u8_at(off)).max(1);
        }
        fmt.frames = (first, self.n_frames - first);
        if usize::from(self.n_formats) < MAX_FORMATS {
            self.formats[usize::from(self.n_formats)] = fmt;
            self.n_formats += 1;
        } else {
            self.skipped.format_overflow += 1;
        }
        Ok(off - start)
    }

    /// `uvc_parse_frame`'s fix-ups: zero intervals become 1; an
    /// uncompressed frame's buffer size is `bpp * w * h / 8`; the default
    /// interval is clamped to the range; `RESTRICT_FRAME_RATE` keeps only
    /// the default interval.
    fn fix_frame(
        &mut self,
        fmt: &Format,
        raw: &FrameDesc,
        width_multiplier: u16,
        quirks: UvcQuirks,
    ) -> Frame {
        let n = usize::from(raw.declared);
        let kept = n.min(MAX_INTERVALS);
        if n > kept {
            self.skipped.interval_overflow += 1;
        }
        let mut f = Frame {
            index: raw.index,
            capabilities: raw.capabilities,
            width: raw.width.wrapping_mul(width_multiplier),
            height: raw.height,
            min_bit_rate: raw.min_bit_rate,
            max_bit_rate: raw.max_bit_rate,
            max_buffer_size: raw.max_buffer_size,
            interval_type: if raw.interval_type == 0 {
                0
            } else {
                raw.interval_type.min(kept as u8)
            },
            default_interval: raw.default_interval,
            bytes_per_line: raw.bytes_per_line,
            intervals: [0; MAX_INTERVALS],
            n_intervals: kept as u8,
        };
        for i in 0..kept {
            f.intervals[i] = if raw.intervals[i] == 0 {
                1
            } else {
                raw.intervals[i]
            };
        }
        if !fmt.compressed {
            f.max_buffer_size = uncompressed_size(fmt.bpp, f.width, f.height);
        }
        f.default_interval = clamp_default(&f);
        if quirks.contains(UvcQuirks::RESTRICT_FRAME_RATE) {
            f.interval_type = 1;
            f.intervals[0] = f.default_interval;
        }
        f
    }

    fn push_frame(&mut self, f: Frame) {
        if usize::from(self.n_frames) < F && usize::from(self.n_frames) < usize::from(u8::MAX) {
            self.frames[usize::from(self.n_frames)] = f;
            self.n_frames += 1;
        } else {
            self.skipped.frame_overflow += 1;
        }
    }

    /// The formats, in descriptor order.
    #[must_use]
    pub fn formats(&self) -> &[Format] {
        &self.formats[..usize::from(self.n_formats)]
    }
    /// The frames of format `i` (an index into [`Streaming::formats`]).
    #[must_use]
    pub fn frames_of(&self, i: usize) -> &[Frame] {
        let Some(f) = self.formats().get(i) else {
            return &[];
        };
        let (a, n) = (usize::from(f.frames.0), usize::from(f.frames.1));
        &self.frames[a..a + n]
    }
    /// The altsettings that carry the streaming endpoint.
    #[must_use]
    pub fn altsettings(&self) -> &[AltSetting] {
        &self.alts[..usize::from(self.n_alts)]
    }
    /// The format with `bFormatIndex == index`.
    #[must_use]
    pub fn format_by_index(&self, index: u8) -> Option<usize> {
        self.formats().iter().position(|f| f.index == index)
    }
    /// The frame of format `fmt` with `bFrameIndex == index`.
    #[must_use]
    pub fn frame_by_index(&self, fmt: usize, index: u8) -> Option<usize> {
        self.frames_of(fmt).iter().position(|f| f.index == index)
    }
    /// The current format.
    #[must_use]
    pub fn current_format(&self) -> Option<&Format> {
        self.formats().get(self.cur_format)
    }
    /// The current frame.
    #[must_use]
    pub fn current_frame(&self) -> Option<&Frame> {
        self.frames_of(self.cur_format).get(self.cur_frame)
    }
    /// A bulk interface (one altsetting; Linux's `num_altsetting == 1`).
    #[must_use]
    pub const fn is_bulk(&self) -> bool {
        self.num_altsettings <= 1
    }
}

/// `format->bpp * frame->wWidth * frame->wHeight / 8` (Linux computes it
/// in `int`; here in 64 bits, truncated to the 32-bit field).
#[must_use]
pub const fn uncompressed_size(bpp: u8, width: u16, height: u16) -> u32 {
    (bpp as u64 * width as u64 * height as u64 / 8) as u32
}

/// `clamp(dwDefaultFrameInterval, dwFrameInterval[0],
/// dwFrameInterval[max])` with `max` the last discrete interval or, for a
/// continuous range, index 1 (the maximum).
#[must_use]
pub fn clamp_default(f: &Frame) -> u32 {
    let iv = f.intervals();
    if iv.is_empty() {
        return f.default_interval;
    }
    let max_index = if f.interval_type != 0 {
        usize::from(f.interval_type) - 1
    } else {
        1
    }
    .min(iv.len() - 1);
    f.default_interval.max(iv[0]).min(iv[max_index])
}

impl Frame {
    /// A frame from its parts (for tests, models and proofs).
    #[must_use]
    pub fn new(index: u8, width: u16, height: u16, interval_type: u8, intervals: &[u32]) -> Self {
        let mut f = Self {
            index,
            width,
            height,
            interval_type,
            n_intervals: intervals.len().min(MAX_INTERVALS) as u8,
            ..NO_FRAME
        };
        let n = usize::from(f.n_intervals);
        f.intervals[..n].copy_from_slice(&intervals[..n]);
        f.default_interval = intervals.first().copied().unwrap_or(0);
        f
    }
}
