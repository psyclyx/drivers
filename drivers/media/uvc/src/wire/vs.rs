//! VideoStreaming interface descriptors (UVC 1.5 3.9, the payload
//! specifications' format and frame descriptors), decoded with
//! `uvc_parse_streaming`'s, `uvc_parse_format`'s and `uvc_parse_frame`'s
//! length rules.
//!
//! Linux hands these parsers the *rest of the interface's class bytes*
//! (`buffer, buflen`), not one descriptor, and checks lengths against
//! that: a short descriptor followed by more bytes passes. The parsers
//! here take the same span ([`DescView::span`](super::DescView::span)) so
//! they accept and refuse exactly what Linux does.

use hw::ByteSource;

use super::{Bitmap, Guid};

/// `UVC_VS_INPUT_HEADER`.
pub const INPUT_HEADER: u8 = 0x01;
/// `UVC_VS_OUTPUT_HEADER`.
pub const OUTPUT_HEADER: u8 = 0x02;
/// `UVC_VS_STILL_IMAGE_FRAME`.
pub const STILL_IMAGE_FRAME: u8 = 0x03;
/// `UVC_VS_FORMAT_UNCOMPRESSED`.
pub const FORMAT_UNCOMPRESSED: u8 = 0x04;
/// `UVC_VS_FRAME_UNCOMPRESSED`.
pub const FRAME_UNCOMPRESSED: u8 = 0x05;
/// `UVC_VS_FORMAT_MJPEG`.
pub const FORMAT_MJPEG: u8 = 0x06;
/// `UVC_VS_FRAME_MJPEG`.
pub const FRAME_MJPEG: u8 = 0x07;
/// `UVC_VS_FORMAT_MPEG2TS`.
pub const FORMAT_MPEG2TS: u8 = 0x0a;
/// `UVC_VS_FORMAT_DV`.
pub const FORMAT_DV: u8 = 0x0c;
/// `UVC_VS_COLORFORMAT`.
pub const COLORFORMAT: u8 = 0x0d;
/// `UVC_VS_FORMAT_FRAME_BASED`.
pub const FORMAT_FRAME_BASED: u8 = 0x10;
/// `UVC_VS_FRAME_FRAME_BASED`.
pub const FRAME_FRAME_BASED: u8 = 0x11;
/// `UVC_VS_FORMAT_STREAM_BASED`.
pub const FORMAT_STREAM_BASED: u8 = 0x12;

/// The frame descriptor subtype that follows a format descriptor
/// (`ftype` in `uvc_parse_format`), 0 for a format without frames (DV).
#[must_use]
pub const fn frame_subtype(format: u8) -> u8 {
    match format {
        FORMAT_UNCOMPRESSED => FRAME_UNCOMPRESSED,
        FORMAT_MJPEG => FRAME_MJPEG,
        FORMAT_FRAME_BASED => FRAME_FRAME_BASED,
        _ => 0,
    }
}

/// A VideoStreaming descriptor Linux refuses (`-EINVAL`: the streaming
/// interface is dropped), by subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Bad(pub u8);

/// Formats whose per-format `bmaControls` a header keeps.
pub const HEADER_FORMATS: usize = 8;

/// Input header (UVC 1.5 3.9.2.1) or output header (3.9.2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StreamHeader {
    /// An output (host to device) stream.
    pub output: bool,
    /// `bNumFormats`.
    pub num_formats: u8,
    /// `wTotalLength`.
    pub total_length: u16,
    /// `bEndpointAddress`.
    pub endpoint: u8,
    /// `bmInfo` (input headers): bit 0 dynamic format change.
    pub info: u8,
    /// `bTerminalLink`.
    pub terminal_link: u8,
    /// `bStillCaptureMethod` (input).
    pub still_capture_method: u8,
    /// `bTriggerSupport` (input).
    pub trigger_support: u8,
    /// `bTriggerUsage` (input).
    pub trigger_usage: u8,
    /// `bControlSize`.
    pub control_size: u8,
    /// `bmaControls[format]` (the first [`HEADER_FORMATS`]).
    pub controls: [Bitmap; HEADER_FORMATS],
}

impl StreamHeader {
    /// `uvc_parse_streaming`'s header step over `span` (the class bytes
    /// from the header on): `size + bNumFormats * bControlSize` must fit
    /// in the span (13 for an input header, 9 for an output header).
    pub fn parse<B: ByteSource + ?Sized>(span: &B) -> Result<Self, Bad> {
        let len = span.len();
        if len < 3 {
            return Err(Bad(INPUT_HEADER));
        }
        let (output, size) = match span.u8_at(2) {
            OUTPUT_HEADER => (true, 9usize),
            INPUT_HEADER => (false, 13usize),
            s => return Err(Bad(s)),
        };
        let p = if len >= 4 {
            usize::from(span.u8_at(3))
        } else {
            0
        };
        let n = if len >= size {
            usize::from(span.u8_at(size - 1))
        } else {
            0
        };
        if len < size + p * n {
            return Err(Bad(span.u8_at(2)));
        }
        let mut h = Self {
            output,
            num_formats: p as u8,
            total_length: span.u16_at(4),
            endpoint: span.u8_at(6),
            control_size: n as u8,
            ..Self::default()
        };
        if output {
            h.terminal_link = span.u8_at(7);
        } else {
            h.info = span.u8_at(7);
            h.terminal_link = span.u8_at(8);
            h.still_capture_method = span.u8_at(9);
            h.trigger_support = span.u8_at(10);
            h.trigger_usage = span.u8_at(11);
        }
        for (i, c) in h.controls.iter_mut().enumerate().take(p) {
            *c = Bitmap::read(span, size + i * n, n);
        }
        Ok(h)
    }
}

/// A format descriptor's fields (uncompressed 3.1.1, MJPEG 3.1.1,
/// frame-based 3.1.1 of the payload specifications, DV).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FormatDesc {
    /// `bDescriptorSubtype`.
    pub kind: u8,
    /// `bFormatIndex`.
    pub index: u8,
    /// `bNumFrameDescriptors`.
    pub num_frames: u8,
    /// `guidFormat` (uncompressed and frame-based).
    pub guid: Option<Guid>,
    /// `bBitsPerPixel` (uncompressed and frame-based).
    pub bpp: u8,
    /// `bDefaultFrameIndex`.
    pub default_frame: u8,
    /// `bAspectRatioX`, `bAspectRatioY`.
    pub aspect: (u8, u8),
    /// `bmInterlaceFlags`.
    pub interlace: u8,
    /// `bCopyProtect`.
    pub copy_protect: u8,
    /// MJPEG `bmFlags` (bit 0: fixed size samples).
    pub flags: u8,
    /// Frame-based `bVariableSize`: the format is compressed.
    pub variable_size: bool,
    /// DV `bFormatType`.
    pub dv_format: u8,
}

impl FormatDesc {
    /// `uvc_parse_format`'s checks over `span`: 27 bytes for an
    /// uncompressed format, 28 frame-based, 11 MJPEG, 9 DV (whose format
    /// type `& 0x7f` must be at most 2). Stream-based and MPEG-2 TS formats
    /// are refused ("unsupported format").
    pub fn parse<B: ByteSource + ?Sized>(span: &B) -> Result<Self, Bad> {
        let len = span.len();
        if len < 4 {
            return Err(Bad(if len >= 3 { span.u8_at(2) } else { 0 }));
        }
        let kind = span.u8_at(2);
        let mut f = Self {
            kind,
            index: span.u8_at(3),
            num_frames: if len >= 5 { span.u8_at(4) } else { 0 },
            ..Self::default()
        };
        match kind {
            FORMAT_UNCOMPRESSED | FORMAT_FRAME_BASED => {
                let n = if kind == FORMAT_UNCOMPRESSED { 27 } else { 28 };
                if len < n {
                    return Err(Bad(kind));
                }
                let mut g = [0u8; 16];
                span.read_into(5, &mut g);
                f.guid = Some(g);
                f.bpp = span.u8_at(21);
                f.default_frame = span.u8_at(22);
                f.aspect = (span.u8_at(23), span.u8_at(24));
                f.interlace = span.u8_at(25);
                f.copy_protect = span.u8_at(26);
                if kind == FORMAT_FRAME_BASED {
                    f.variable_size = span.u8_at(27) != 0;
                }
            }
            FORMAT_MJPEG => {
                if len < 11 {
                    return Err(Bad(kind));
                }
                f.flags = span.u8_at(5);
                f.default_frame = span.u8_at(6);
                f.aspect = (span.u8_at(7), span.u8_at(8));
                f.interlace = span.u8_at(9);
                f.copy_protect = span.u8_at(10);
            }
            FORMAT_DV => {
                if len < 9 || span.u8_at(8) & 0x7f > 2 {
                    return Err(Bad(kind));
                }
                f.num_frames = 0;
                f.dv_format = span.u8_at(8);
            }
            _ => return Err(Bad(kind)),
        }
        Ok(f)
    }
}

/// Frame intervals a frame keeps (`bFrameIntervalType`; Linux has no
/// limit, cameras list up to about ten).
pub const MAX_INTERVALS: usize = 12;

/// A frame descriptor's fields (uncompressed/MJPEG 3.1.2, frame-based
/// 3.1.2), raw: the fix-ups of `uvc_parse_frame` that depend on the
/// format and the quirks are the streaming parser's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FrameDesc {
    /// `bDescriptorSubtype`.
    pub kind: u8,
    /// `bLength`.
    pub length: u8,
    /// `bFrameIndex`.
    pub index: u8,
    /// `bmCapabilities`.
    pub capabilities: u8,
    /// `wWidth`.
    pub width: u16,
    /// `wHeight`.
    pub height: u16,
    /// `dwMinBitRate`.
    pub min_bit_rate: u32,
    /// `dwMaxBitRate`.
    pub max_bit_rate: u32,
    /// `dwMaxVideoFrameBufferSize` (0 for frame-based frames).
    pub max_buffer_size: u32,
    /// `dwDefaultFrameInterval` (100 ns units).
    pub default_interval: u32,
    /// `bFrameIntervalType`: 0 continuous (min, max, step), else the count.
    pub interval_type: u8,
    /// Frame-based `dwBytesPerLine`.
    pub bytes_per_line: u32,
    /// `dwFrameInterval[]` as read (zeros kept; the first [`MAX_INTERVALS`]).
    pub intervals: [u32; MAX_INTERVALS],
    /// Intervals the descriptor carries: `bFrameIntervalType`, or 3 when 0.
    pub declared: u8,
}

impl FrameDesc {
    /// `uvc_parse_frame`'s checks over `span`: `n = bFrameIntervalType`
    /// (byte 25, or 21 for frame-based; 3 when zero), and the span must
    /// hold `26 + 4n` bytes.
    pub fn parse<B: ByteSource + ?Sized>(span: &B) -> Result<Self, Bad> {
        let len = span.len();
        let kind = if len >= 3 { span.u8_at(2) } else { 0 };
        let fb = kind == FRAME_FRAME_BASED;
        let n = if fb {
            if len > 21 { span.u8_at(21) } else { 0 }
        } else if len > 25 {
            span.u8_at(25)
        } else {
            0
        };
        let n = if n == 0 { 3 } else { n };
        if len < 26 + 4 * usize::from(n) {
            return Err(Bad(kind));
        }
        let mut f = Self {
            kind,
            length: span.u8_at(0),
            index: span.u8_at(3),
            capabilities: span.u8_at(4),
            width: span.u16_at(5),
            height: span.u16_at(7),
            min_bit_rate: span.u32_at(9),
            max_bit_rate: span.u32_at(13),
            declared: n,
            ..Self::default()
        };
        if fb {
            f.default_interval = span.u32_at(17);
            f.interval_type = span.u8_at(21);
            f.bytes_per_line = span.u32_at(22);
        } else {
            f.max_buffer_size = span.u32_at(17);
            f.default_interval = span.u32_at(21);
            f.interval_type = span.u8_at(25);
        }
        for (i, iv) in f.intervals.iter_mut().enumerate().take(usize::from(n)) {
            *iv = span.u32_at(26 + 4 * i);
        }
        Ok(f)
    }
}

/// Image sizes and compression patterns a still image frame keeps.
pub const MAX_STILL: usize = 8;

/// Still image frame descriptor (UVC 1.5 3.9.2.5). Linux skips it after
/// the frames; it is parsed here for a caller that implements still
/// capture method 2 or 3.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StillImageFrame {
    /// `bEndpointAddress` (method 3: a bulk endpoint; 0 otherwise).
    pub endpoint: u8,
    /// `(wWidth, wHeight)` patterns.
    pub sizes: [(u16, u16); MAX_STILL],
    /// Patterns kept.
    pub n_sizes: u8,
    /// `bCompression` values.
    pub compression: [u8; MAX_STILL],
    /// Compression patterns kept.
    pub n_compression: u8,
}

impl StillImageFrame {
    /// One still image frame descriptor (its bLength bytes): `None` when
    /// it is shorter than its counts say.
    pub fn parse<B: ByteSource + ?Sized>(d: &B) -> Option<Self> {
        if d.len() < 5 || d.u8_at(2) != STILL_IMAGE_FRAME {
            return None;
        }
        let n = usize::from(d.u8_at(4));
        let c_at = 5 + 4 * n;
        if d.len() < c_at + 1 {
            return None;
        }
        let m = usize::from(d.u8_at(c_at));
        if d.len() < c_at + 1 + m {
            return None;
        }
        let mut s = Self {
            endpoint: d.u8_at(3),
            n_sizes: n.min(MAX_STILL) as u8,
            n_compression: m.min(MAX_STILL) as u8,
            ..Self::default()
        };
        for i in 0..usize::from(s.n_sizes) {
            s.sizes[i] = (d.u16_at(5 + 4 * i), d.u16_at(7 + 4 * i));
        }
        for i in 0..usize::from(s.n_compression) {
            s.compression[i] = d.u8_at(c_at + 1 + i);
        }
        Some(s)
    }
    /// The image sizes kept.
    #[must_use]
    pub fn sizes(&self) -> &[(u16, u16)] {
        &self.sizes[..usize::from(self.n_sizes)]
    }
}

/// Color matching descriptor (UVC 1.5 3.9.2.6): the raw codes; Linux maps
/// them to V4L2 colorspace, transfer function and Y'CbCr encoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ColorMatching {
    /// `bColorPrimaries`.
    pub primaries: u8,
    /// `bTransferCharacteristics`.
    pub transfer: u8,
    /// `bMatrixCoefficients`.
    pub matrix: u8,
}

impl ColorMatching {
    /// What a format without a color matching descriptor gets: Linux sets
    /// `V4L2_COLORSPACE_SRGB` and leaves the rest default (code 1, BT.709
    /// primaries, maps to the same colorspace).
    pub const DEFAULT: Self = Self {
        primaries: 1,
        transfer: 0,
        matrix: 0,
    };

    /// `UVC_VS_COLORFORMAT` over `span`: at least 6 bytes.
    pub fn parse<B: ByteSource + ?Sized>(span: &B) -> Result<Self, Bad> {
        if span.len() < 6 {
            return Err(Bad(COLORFORMAT));
        }
        Ok(Self {
            primaries: span.u8_at(3),
            transfer: span.u8_at(4),
            matrix: span.u8_at(5),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn frame(kind: u8, n: u8, intervals: &[u32]) -> Vec<u8> {
        let mut v = std::vec![0, 0x24, kind, 1, 0];
        v.extend_from_slice(&640u16.to_le_bytes());
        v.extend_from_slice(&480u16.to_le_bytes());
        v.extend_from_slice(&[0; 8]);
        v.extend_from_slice(&614_400u32.to_le_bytes());
        v.extend_from_slice(&333_333u32.to_le_bytes());
        v.push(n);
        for i in intervals {
            v.extend_from_slice(&i.to_le_bytes());
        }
        v[0] = v.len() as u8;
        v
    }

    #[test]
    fn frame_rules() {
        let f = frame(FRAME_UNCOMPRESSED, 2, &[333_333, 666_666]);
        let d = FrameDesc::parse(&f[..]).unwrap();
        assert_eq!((d.width, d.height, d.declared), (640, 480, 2));
        assert_eq!(&d.intervals[..2], &[333_333, 666_666]);
        assert_eq!(d.max_buffer_size, 614_400);
        assert_eq!(
            FrameDesc::parse(&f[..f.len() - 1]),
            Err(Bad(FRAME_UNCOMPRESSED))
        );
        // Continuous: three values even though bFrameIntervalType is 0.
        let c = frame(FRAME_MJPEG, 0, &[333_333, 1_000_000, 333_333]);
        assert_eq!(FrameDesc::parse(&c[..]).unwrap().declared, 3);
        assert!(FrameDesc::parse(&c[..c.len() - 4]).is_err());
    }

    #[test]
    fn header_rules() {
        let h = [
            14u8,
            0x24,
            INPUT_HEADER,
            2,
            0,
            0,
            0x81,
            0,
            3,
            0,
            0,
            0,
            1,
            0,
            4,
        ];
        let s = StreamHeader::parse(&h[..]).unwrap();
        assert_eq!(
            (s.num_formats, s.endpoint, s.terminal_link, s.control_size),
            (2, 0x81, 3, 1)
        );
        assert!(s.controls[1].test(2));
        assert_eq!(StreamHeader::parse(&h[..14]), Err(Bad(INPUT_HEADER)));
        let o = [9u8, 0x24, OUTPUT_HEADER, 1, 0, 0, 0x02, 4, 0];
        assert!(StreamHeader::parse(&o[..]).unwrap().output);
        assert_eq!(StreamHeader::parse(&[3u8, 0x24, 7][..]), Err(Bad(7)));
    }

    #[test]
    fn still_frame() {
        let d = [
            16u8,
            0x24,
            STILL_IMAGE_FRAME,
            0,
            2,
            0x80,
            2,
            0xe0,
            1,
            0x40,
            1,
            0xf0,
            0,
            2,
            1,
            5,
        ];
        let s = StillImageFrame::parse(&d[..]).unwrap();
        assert_eq!(s.sizes(), [(640, 480), (320, 240)]);
        assert_eq!(&s.compression[..2], &[1, 5]);
        assert!(StillImageFrame::parse(&d[..15]).is_none());
    }

    proptest! {
        /// Every parser is total over arbitrary spans and keeps Linux's
        /// length rules.
        #[test]
        fn parsers_total(bytes in proptest::collection::vec(any::<u8>(), 0..96)) {
            let b = &bytes[..];
            if let Ok(h) = StreamHeader::parse(b) {
                let size = if h.output { 9 } else { 13 };
                prop_assert!(b.len() >= size + usize::from(h.num_formats) * usize::from(h.control_size));
            }
            if let Ok(f) = FormatDesc::parse(b) {
                prop_assert!(matches!(f.kind, FORMAT_UNCOMPRESSED | FORMAT_FRAME_BASED | FORMAT_MJPEG | FORMAT_DV));
            }
            if let Ok(f) = FrameDesc::parse(b) {
                prop_assert!(b.len() >= 26 + 4 * usize::from(f.declared));
                prop_assert!(f.declared >= 1);
            }
            let _ = StillImageFrame::parse(b);
            let _ = ColorMatching::parse(b);
        }
    }
}
