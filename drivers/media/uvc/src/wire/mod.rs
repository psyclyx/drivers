//! On-the-wire data of the USB Video Class (UVC 1.0, 1.1 and 1.5):
//! class-specific descriptors, class requests, the probe/commit control
//! block, payload headers and status packets. Pure decode (and, for what
//! the host sends, encode) over [`ByteSource`] or byte slices, usable on
//! its own by a reader of a descriptor dump or a bus capture, or a fuzzer.
//!
//! Layouts and constants follow `include/uapi/linux/usb/video.h`,
//! `include/linux/usb/uvc.h` and `drivers/media/common/uvc.c`; names match
//! the Linux `#define`s.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`vc`] | VideoControl interface: header, input/camera/media-transport terminals, output terminal, selector/processing/extension units (and Logitech's vendor extension unit), the interrupt endpoint descriptor. |
//! | [`vs`] | VideoStreaming interface: input/output header, uncompressed/MJPEG/frame-based/DV format and frame descriptors, still image frame, color matching. |
//! | [`request`] | Class requests (`SET_CUR`, `GET_CUR/MIN/MAX/RES/LEN/INFO/DEF`), control selectors, the request error codes, and a decoder for any UVC class request. |
//! | [`probe`] | The video probe and commit control block ([`probe::StreamingControl`]) in its 26/34/48-byte UVC 1.0/1.1/1.5 forms. |
//! | [`payload`] | The payload header (`bHeaderLength`, `bmHeaderInfo`, PTS, SCR). |
//! | [`status`] | Status interrupt packets (control change, button, stream error). |

use hw::ByteSource;

pub mod payload;
pub mod probe;
pub mod request;
pub mod status;
pub mod vc;
pub mod vs;

/// `USB_CLASS_VIDEO`.
pub const CLASS_VIDEO: u8 = 0x0e;
/// `USB_CLASS_VENDOR_SPEC` (Logitech's early cameras announce their
/// interfaces as vendor specific).
pub const CLASS_VENDOR_SPEC: u8 = 0xff;

/// `UVC_SC_UNDEFINED`.
pub const SC_UNDEFINED: u8 = 0x00;
/// `UVC_SC_VIDEOCONTROL`.
pub const SC_VIDEOCONTROL: u8 = 0x01;
/// `UVC_SC_VIDEOSTREAMING`.
pub const SC_VIDEOSTREAMING: u8 = 0x02;
/// `UVC_SC_VIDEO_INTERFACE_COLLECTION` (the IAD's function subclass).
pub const SC_VIDEO_INTERFACE_COLLECTION: u8 = 0x03;

/// `UVC_PC_PROTOCOL_UNDEFINED`.
pub const PC_PROTOCOL_UNDEFINED: u8 = 0x00;
/// `UVC_PC_PROTOCOL_15`.
pub const PC_PROTOCOL_15: u8 = 0x01;

/// `USB_DT_CS_INTERFACE`.
pub const DT_CS_INTERFACE: u8 = 0x24;
/// `USB_DT_CS_ENDPOINT`.
pub const DT_CS_ENDPOINT: u8 = 0x25;

/// A 16-byte GUID in the byte order descriptors carry it (Linux keeps the
/// raw bytes; `UVC_GUID_*`).
pub type Guid = [u8; 16];

/// `UVC_GUID_*` entity and format GUIDs (`include/linux/usb/uvc.h`).
pub mod guid {
    use super::Guid;

    const fn std(a: u8, b: u8, c: u8, d: u8) -> Guid {
        [
            a, b, c, d, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71,
        ]
    }
    const fn tail(last2: u8, last: u8) -> Guid {
        [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, last2, last]
    }

    /// `UVC_GUID_UVC_CAMERA`: the camera terminal's controls.
    pub const UVC_CAMERA: Guid = tail(0x00, 0x01);
    /// `UVC_GUID_UVC_OUTPUT`.
    pub const UVC_OUTPUT: Guid = tail(0x00, 0x02);
    /// `UVC_GUID_UVC_MEDIA_TRANSPORT_INPUT`.
    pub const UVC_MEDIA_TRANSPORT_INPUT: Guid = tail(0x00, 0x03);
    /// `UVC_GUID_UVC_PROCESSING`: the processing unit's controls.
    pub const UVC_PROCESSING: Guid = tail(0x01, 0x01);
    /// `UVC_GUID_UVC_SELECTOR`.
    pub const UVC_SELECTOR: Guid = tail(0x01, 0x02);
    /// `UVC_GUID_EXT_GPIO_CONTROLLER` (the driver's privacy GPIO entity).
    pub const EXT_GPIO_CONTROLLER: Guid = tail(0x01, 0x03);
    /// `UVC_GUID_CHROMEOS_XU`.
    pub const CHROMEOS_XU: Guid = [
        0x24, 0xe9, 0xd7, 0x74, 0xc9, 0x49, 0x45, 0x4a, 0x98, 0xa3, 0xc8, 0x07, 0x7e, 0x05, 0x1c,
        0xa3,
    ];
    /// `UVC_GUID_MSXU_1_5`.
    pub const MSXU_1_5: Guid = [
        0xdc, 0x95, 0x3f, 0x0f, 0x32, 0x26, 0x4e, 0x4c, 0x92, 0xc9, 0xa0, 0x47, 0x82, 0xf4, 0x3b,
        0xc8,
    ];
    /// `UVC_GUID_LOGITECH_MOTOR_CONTROL_V1`.
    pub const LOGITECH_MOTOR_CONTROL_V1: Guid = [
        0x82, 0x06, 0x61, 0x63, 0x70, 0x50, 0xab, 0x49, 0xb8, 0xcc, 0xb3, 0x85, 0x5e, 0x8d, 0x22,
        0x56,
    ];
    /// `UVC_GUID_LOGITECH_PERIPHERAL`.
    pub const LOGITECH_PERIPHERAL: Guid = [
        0x21, 0x2d, 0xe5, 0xff, 0x30, 0x80, 0x2c, 0x4e, 0x82, 0xd9, 0xf5, 0x87, 0xd0, 0x05, 0x40,
        0xbd,
    ];
    /// `UVC_GUID_LOGITECH_USER_HW_CONTROL_V1`.
    pub const LOGITECH_USER_HW_CONTROL_V1: Guid = [
        0x82, 0x06, 0x61, 0x63, 0x70, 0x50, 0xab, 0x49, 0xb8, 0xcc, 0xb3, 0x85, 0x5e, 0x8d, 0x22,
        0x1f,
    ];

    /// `UVC_GUID_FORMAT_MJPEG`.
    pub const FORMAT_MJPEG: Guid = std(b'M', b'J', b'P', b'G');
    /// `UVC_GUID_FORMAT_YUY2`.
    pub const FORMAT_YUY2: Guid = std(b'Y', b'U', b'Y', b'2');
    /// `UVC_GUID_FORMAT_YUY2_ISIGHT` (byte 11 is 0x00, not 0xaa).
    pub const FORMAT_YUY2_ISIGHT: Guid = [
        b'Y', b'U', b'Y', b'2', 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x38, 0x9b,
        0x71,
    ];
    /// `UVC_GUID_FORMAT_NV12`.
    pub const FORMAT_NV12: Guid = std(b'N', b'V', b'1', b'2');
    /// `UVC_GUID_FORMAT_YV12`.
    pub const FORMAT_YV12: Guid = std(b'Y', b'V', b'1', b'2');
    /// `UVC_GUID_FORMAT_I420`.
    pub const FORMAT_I420: Guid = std(b'I', b'4', b'2', b'0');
    /// `UVC_GUID_FORMAT_UYVY`.
    pub const FORMAT_UYVY: Guid = std(b'U', b'Y', b'V', b'Y');
    /// `UVC_GUID_FORMAT_Y800`.
    pub const FORMAT_Y800: Guid = std(b'Y', b'8', b'0', b'0');
    /// `UVC_GUID_FORMAT_Y8`.
    pub const FORMAT_Y8: Guid = std(b'Y', b'8', b' ', b' ');
    /// `UVC_GUID_FORMAT_Y10`.
    pub const FORMAT_Y10: Guid = std(b'Y', b'1', b'0', b' ');
    /// `UVC_GUID_FORMAT_Y12`.
    pub const FORMAT_Y12: Guid = std(b'Y', b'1', b'2', b' ');
    /// `UVC_GUID_FORMAT_Y16`.
    pub const FORMAT_Y16: Guid = std(b'Y', b'1', b'6', b' ');
    /// `UVC_GUID_FORMAT_BY8`.
    pub const FORMAT_BY8: Guid = std(b'B', b'Y', b'8', b' ');
    /// `UVC_GUID_FORMAT_BA81`.
    pub const FORMAT_BA81: Guid = std(b'B', b'A', b'8', b'1');
    /// `UVC_GUID_FORMAT_GBRG`.
    pub const FORMAT_GBRG: Guid = std(b'G', b'B', b'R', b'G');
    /// `UVC_GUID_FORMAT_GRBG`.
    pub const FORMAT_GRBG: Guid = std(b'G', b'R', b'B', b'G');
    /// `UVC_GUID_FORMAT_RGGB`.
    pub const FORMAT_RGGB: Guid = std(b'R', b'G', b'G', b'B');
    /// `UVC_GUID_FORMAT_BG16`.
    pub const FORMAT_BG16: Guid = std(b'B', b'G', b'1', b'6');
    /// `UVC_GUID_FORMAT_GB16`.
    pub const FORMAT_GB16: Guid = std(b'G', b'B', b'1', b'6');
    /// `UVC_GUID_FORMAT_RG16`.
    pub const FORMAT_RG16: Guid = std(b'R', b'G', b'1', b'6');
    /// `UVC_GUID_FORMAT_GR16`.
    pub const FORMAT_GR16: Guid = std(b'G', b'R', b'1', b'6');
    /// `UVC_GUID_FORMAT_RGBP`.
    pub const FORMAT_RGBP: Guid = std(b'R', b'G', b'B', b'P');
    /// `UVC_GUID_FORMAT_BGR3`.
    pub const FORMAT_BGR3: Guid = [
        0x7d, 0xeb, 0x36, 0xe4, 0x4f, 0x52, 0xce, 0x11, 0x9f, 0x53, 0x00, 0x20, 0xaf, 0x0b, 0xa7,
        0x70,
    ];
    /// `UVC_GUID_FORMAT_BGR4`.
    pub const FORMAT_BGR4: Guid = [
        0x7e, 0xeb, 0x36, 0xe4, 0x4f, 0x52, 0xce, 0x11, 0x9f, 0x53, 0x00, 0x20, 0xaf, 0x0b, 0xa7,
        0x70,
    ];
    /// `UVC_GUID_FORMAT_M420`.
    pub const FORMAT_M420: Guid = std(b'M', b'4', b'2', b'0');
    /// `UVC_GUID_FORMAT_P010`.
    pub const FORMAT_P010: Guid = std(b'P', b'0', b'1', b'0');
    /// `UVC_GUID_FORMAT_H264`.
    pub const FORMAT_H264: Guid = std(b'H', b'2', b'6', b'4');
    /// `UVC_GUID_FORMAT_H265`.
    pub const FORMAT_H265: Guid = std(b'H', b'2', b'6', b'5');
    /// `UVC_GUID_FORMAT_Y8I`.
    pub const FORMAT_Y8I: Guid = std(b'Y', b'8', b'I', b' ');
    /// `UVC_GUID_FORMAT_Y12I`.
    pub const FORMAT_Y12I: Guid = std(b'Y', b'1', b'2', b'I');
    /// `UVC_GUID_FORMAT_Y16I`.
    pub const FORMAT_Y16I: Guid = std(b'Y', b'1', b'6', b'I');
    /// `UVC_GUID_FORMAT_Z16`.
    pub const FORMAT_Z16: Guid = std(b'Z', b'1', b'6', b' ');
    /// `UVC_GUID_FORMAT_RW10`.
    pub const FORMAT_RW10: Guid = std(b'R', b'W', b'1', b'0');
    /// `UVC_GUID_FORMAT_INVZ`.
    pub const FORMAT_INVZ: Guid = [
        b'I', b'N', b'V', b'Z', 0x90, 0x2d, 0x58, 0x4a, 0x92, 0x0b, 0x77, 0x3f, 0x1f, 0x2c, 0x55,
        0x6b,
    ];
    /// `UVC_GUID_FORMAT_INZI`.
    pub const FORMAT_INZI: Guid = [
        b'I', b'N', b'Z', b'I', 0x66, 0x1a, 0x42, 0xa2, 0x90, 0x65, 0xd0, 0x18, 0x14, 0xa8, 0xef,
        0x8a,
    ];
    /// `UVC_GUID_FORMAT_INVI`.
    pub const FORMAT_INVI: Guid = [
        b'I', b'N', b'V', b'I', 0xdb, 0x57, 0x49, 0x5e, 0x8e, 0x3f, 0xf4, 0x79, 0x53, 0x2b, 0x94,
        0x6f,
    ];
    /// `UVC_GUID_FORMAT_CNF4`.
    pub const FORMAT_CNF4: Guid = std(b'C', b' ', b' ', b' ');
    /// `UVC_GUID_FORMAT_D3DFMT_L8`.
    pub const FORMAT_D3DFMT_L8: Guid = std(0x32, 0x00, 0x00, 0x00);
    /// `UVC_GUID_FORMAT_D3DFMT_R5G6B5`.
    pub const FORMAT_D3DFMT_R5G6B5: Guid = [
        0x7b, 0xeb, 0x36, 0xe4, 0x4f, 0x52, 0xce, 0x11, 0x9f, 0x53, 0x00, 0x20, 0xaf, 0x0b, 0xa7,
        0x70,
    ];
    /// `UVC_GUID_FORMAT_KSMEDIA_L8_IR`.
    pub const FORMAT_KSMEDIA_L8_IR: Guid = [
        0x32, 0x00, 0x00, 0x00, 0x02, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b,
        0x71,
    ];
    /// `UVC_GUID_FORMAT_HEVC`.
    pub const FORMAT_HEVC: Guid = std(b'H', b'E', b'V', b'C');
}

/// A V4L2 pixel format code (`v4l2_fourcc(a, b, c, d)`): what Linux
/// reports a UVC format as.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FourCc(pub u32);

impl FourCc {
    /// `v4l2_fourcc(a, b, c, d)`.
    #[must_use]
    pub const fn new(a: u8, b: u8, c: u8, d: u8) -> Self {
        Self(a as u32 | (b as u32) << 8 | (c as u32) << 16 | (d as u32) << 24)
    }
    /// The four characters.
    #[must_use]
    pub const fn chars(self) -> [u8; 4] {
        self.0.to_le_bytes()
    }

    /// `V4L2_PIX_FMT_YUYV`.
    pub const YUYV: Self = Self::new(b'Y', b'U', b'Y', b'V');
    /// `V4L2_PIX_FMT_NV12`.
    pub const NV12: Self = Self::new(b'N', b'V', b'1', b'2');
    /// `V4L2_PIX_FMT_MJPEG`.
    pub const MJPEG: Self = Self::new(b'M', b'J', b'P', b'G');
    /// `V4L2_PIX_FMT_JPEG`.
    pub const JPEG: Self = Self::new(b'J', b'P', b'E', b'G');
    /// `V4L2_PIX_FMT_YVU420`.
    pub const YVU420: Self = Self::new(b'Y', b'V', b'1', b'2');
    /// `V4L2_PIX_FMT_YUV420`.
    pub const YUV420: Self = Self::new(b'Y', b'U', b'1', b'2');
    /// `V4L2_PIX_FMT_M420`.
    pub const M420: Self = Self::new(b'M', b'4', b'2', b'0');
    /// `V4L2_PIX_FMT_P010`.
    pub const P010: Self = Self::new(b'P', b'0', b'1', b'0');
    /// `V4L2_PIX_FMT_UYVY`.
    pub const UYVY: Self = Self::new(b'U', b'Y', b'V', b'Y');
    /// `V4L2_PIX_FMT_GREY`.
    pub const GREY: Self = Self::new(b'G', b'R', b'E', b'Y');
    /// `V4L2_PIX_FMT_Y10`.
    pub const Y10: Self = Self::new(b'Y', b'1', b'0', b' ');
    /// `V4L2_PIX_FMT_Y12`.
    pub const Y12: Self = Self::new(b'Y', b'1', b'2', b' ');
    /// `V4L2_PIX_FMT_Y16`.
    pub const Y16: Self = Self::new(b'Y', b'1', b'6', b' ');
    /// `V4L2_PIX_FMT_SBGGR8`.
    pub const SBGGR8: Self = Self::new(b'B', b'A', b'8', b'1');
    /// `V4L2_PIX_FMT_SGBRG8`.
    pub const SGBRG8: Self = Self::new(b'G', b'B', b'R', b'G');
    /// `V4L2_PIX_FMT_SGRBG8`.
    pub const SGRBG8: Self = Self::new(b'G', b'R', b'B', b'G');
    /// `V4L2_PIX_FMT_SRGGB8`.
    pub const SRGGB8: Self = Self::new(b'R', b'G', b'G', b'B');
    /// `V4L2_PIX_FMT_RGB565`.
    pub const RGB565: Self = Self::new(b'R', b'G', b'B', b'P');
    /// `V4L2_PIX_FMT_BGR24`.
    pub const BGR24: Self = Self::new(b'B', b'G', b'R', b'3');
    /// `V4L2_PIX_FMT_XBGR32`.
    pub const XBGR32: Self = Self::new(b'X', b'R', b'2', b'4');
    /// `V4L2_PIX_FMT_H264`.
    pub const H264: Self = Self::new(b'H', b'2', b'6', b'4');
    /// `V4L2_PIX_FMT_HEVC`.
    pub const HEVC: Self = Self::new(b'H', b'E', b'V', b'C');
    /// `V4L2_PIX_FMT_Y8I`.
    pub const Y8I: Self = Self::new(b'Y', b'8', b'I', b' ');
    /// `V4L2_PIX_FMT_Y12I`.
    pub const Y12I: Self = Self::new(b'Y', b'1', b'2', b'I');
    /// `V4L2_PIX_FMT_Y16I`.
    pub const Y16I: Self = Self::new(b'Y', b'1', b'6', b'I');
    /// `V4L2_PIX_FMT_Z16`.
    pub const Z16: Self = Self::new(b'Z', b'1', b'6', b' ');
    /// `V4L2_PIX_FMT_SRGGB10P`.
    pub const SRGGB10P: Self = Self::new(b'p', b'R', b'A', b'A');
    /// `V4L2_PIX_FMT_SBGGR16`.
    pub const SBGGR16: Self = Self::new(b'B', b'Y', b'R', b'2');
    /// `V4L2_PIX_FMT_SGBRG16`.
    pub const SGBRG16: Self = Self::new(b'G', b'B', b'1', b'6');
    /// `V4L2_PIX_FMT_SRGGB16`.
    pub const SRGGB16: Self = Self::new(b'R', b'G', b'1', b'6');
    /// `V4L2_PIX_FMT_SGRBG16`.
    pub const SGRBG16: Self = Self::new(b'G', b'R', b'1', b'6');
    /// `V4L2_PIX_FMT_INZI`.
    pub const INZI: Self = Self::new(b'I', b'N', b'Z', b'I');
    /// `V4L2_PIX_FMT_CNF4`.
    pub const CNF4: Self = Self::new(b'C', b'N', b'F', b'4');
    /// `V4L2_PIX_FMT_DV`.
    pub const DV: Self = Self::new(b'd', b'v', b's', b'd');
}

impl core::fmt::Debug for FourCc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let c = self.chars();
        let p = |b: u8| {
            if b.is_ascii_graphic() || b == b' ' {
                b as char
            } else {
                '.'
            }
        };
        write!(f, "{}{}{}{}", p(c[0]), p(c[1]), p(c[2]), p(c[3]))
    }
}

/// `uvc_fmts[]` (`drivers/media/common/uvc.c`): format GUID → V4L2 pixel
/// format, in Linux's order (the first match wins).
pub const FORMATS: &[(Guid, FourCc)] = &[
    (guid::FORMAT_YUY2, FourCc::YUYV),
    (guid::FORMAT_YUY2_ISIGHT, FourCc::YUYV),
    (guid::FORMAT_NV12, FourCc::NV12),
    (guid::FORMAT_MJPEG, FourCc::MJPEG),
    (guid::FORMAT_YV12, FourCc::YVU420),
    (guid::FORMAT_I420, FourCc::YUV420),
    (guid::FORMAT_M420, FourCc::M420),
    (guid::FORMAT_P010, FourCc::P010),
    (guid::FORMAT_UYVY, FourCc::UYVY),
    (guid::FORMAT_Y800, FourCc::GREY),
    (guid::FORMAT_Y8, FourCc::GREY),
    (guid::FORMAT_D3DFMT_L8, FourCc::GREY),
    (guid::FORMAT_KSMEDIA_L8_IR, FourCc::GREY),
    (guid::FORMAT_Y10, FourCc::Y10),
    (guid::FORMAT_Y12, FourCc::Y12),
    (guid::FORMAT_Y16, FourCc::Y16),
    (guid::FORMAT_BY8, FourCc::SBGGR8),
    (guid::FORMAT_BA81, FourCc::SBGGR8),
    (guid::FORMAT_GBRG, FourCc::SGBRG8),
    (guid::FORMAT_GRBG, FourCc::SGRBG8),
    (guid::FORMAT_RGGB, FourCc::SRGGB8),
    (guid::FORMAT_RGBP, FourCc::RGB565),
    (guid::FORMAT_D3DFMT_R5G6B5, FourCc::RGB565),
    (guid::FORMAT_BGR3, FourCc::BGR24),
    (guid::FORMAT_BGR4, FourCc::XBGR32),
    (guid::FORMAT_H264, FourCc::H264),
    (guid::FORMAT_H265, FourCc::HEVC),
    (guid::FORMAT_Y8I, FourCc::Y8I),
    (guid::FORMAT_Y12I, FourCc::Y12I),
    (guid::FORMAT_Y16I, FourCc::Y16I),
    (guid::FORMAT_Z16, FourCc::Z16),
    (guid::FORMAT_RW10, FourCc::SRGGB10P),
    (guid::FORMAT_BG16, FourCc::SBGGR16),
    (guid::FORMAT_GB16, FourCc::SGBRG16),
    (guid::FORMAT_RG16, FourCc::SRGGB16),
    (guid::FORMAT_GR16, FourCc::SGRBG16),
    (guid::FORMAT_INVZ, FourCc::Z16),
    (guid::FORMAT_INVI, FourCc::Y10),
    (guid::FORMAT_INZI, FourCc::INZI),
    (guid::FORMAT_CNF4, FourCc::CNF4),
    (guid::FORMAT_HEVC, FourCc::HEVC),
];

/// `uvc_format_by_guid`: the V4L2 format of a format GUID, `None` for an
/// unknown one (Linux then skips the format descriptor: "Unknown video
/// format").
#[must_use]
pub fn format_by_guid(g: &Guid) -> Option<FourCc> {
    FORMATS.iter().find(|(k, _)| k == g).map(|&(_, f)| f)
}

/// The bytes of a descriptor at `off`, clamped to its bLength and the
/// source, as a sub-view, so a parser sees only its own descriptor.
#[derive(Debug, Clone, Copy)]
pub struct DescView<'a, B: ?Sized> {
    src: &'a B,
    off: usize,
    len: usize,
}

impl<'a, B: ByteSource + ?Sized> DescView<'a, B> {
    /// The descriptor starting at `off` (its own bLength).
    #[must_use]
    pub fn at(src: &'a B, off: usize) -> Self {
        let avail = src.len().saturating_sub(off);
        let len = if avail == 0 {
            0
        } else {
            usize::from(src.u8_at(off)).min(avail)
        };
        Self { src, off, len }
    }
    /// `len` bytes starting at `off`, clamped to the source: what Linux
    /// calls `buffer, buflen` when a parser is handed the rest of the
    /// interface's extra bytes rather than one descriptor.
    #[must_use]
    pub fn span(src: &'a B, off: usize, len: usize) -> Self {
        let avail = src.len().saturating_sub(off);
        Self {
            src,
            off,
            len: len.min(avail),
        }
    }
}

impl<B: ByteSource + ?Sized> ByteSource for DescView<'_, B> {
    #[inline]
    fn len(&self) -> usize {
        self.len
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        // Reads past the view are zero (Linux's descriptor checks keep
        // every read inside; this keeps a parser total if one does not).
        if dst.is_empty() {
            return;
        }
        let end = offset.saturating_add(dst.len());
        if end <= self.len {
            self.src.read_into(self.off + offset, dst);
        } else {
            dst.fill(0);
            if offset < self.len {
                let n = self.len - offset;
                self.src.read_into(self.off + offset, &mut dst[..n]);
            }
        }
    }
}

/// A fixed-capacity bitmap of controls (`bmControls`), keeping its first
/// [`Bitmap::CAPACITY`] bytes and the declared size.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Bitmap {
    bytes: [u8; Bitmap::CAPACITY],
    size: u8,
}

impl Bitmap {
    /// Bytes kept (64 controls).
    pub const CAPACITY: usize = 8;

    /// No controls.
    pub const EMPTY: Self = Self {
        bytes: [0; Self::CAPACITY],
        size: 0,
    };

    /// The bitmap of `size` bytes at `off` in `b` (bytes past the capacity
    /// are dropped; `size` is kept as declared, up to 255).
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(b: &B, off: usize, size: usize) -> Self {
        let mut m = Self {
            bytes: [0; Self::CAPACITY],
            size: size.min(255) as u8,
        };
        let n = size.min(Self::CAPACITY);
        b.read_into(off, &mut m.bytes[..n]);
        m
    }
    /// A bitmap from bytes.
    #[must_use]
    pub fn from_bytes(bytes: &[u8]) -> Self {
        let mut m = Self {
            bytes: [0; Self::CAPACITY],
            size: bytes.len().min(255) as u8,
        };
        let n = bytes.len().min(Self::CAPACITY);
        m.bytes[..n].copy_from_slice(&bytes[..n]);
        m
    }
    /// The declared size in bytes (`bControlSize`).
    #[must_use]
    pub const fn size(&self) -> u8 {
        self.size
    }
    /// The bytes kept.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..(self.size as usize).min(Self::CAPACITY)]
    }
    /// Bits addressable: `8 * min(size, CAPACITY)`.
    #[must_use]
    pub const fn bits(&self) -> usize {
        8 * if (self.size as usize) < Self::CAPACITY {
            self.size as usize
        } else {
            Self::CAPACITY
        }
    }
    /// `uvc_test_bit`.
    #[must_use]
    pub const fn test(&self, bit: usize) -> bool {
        bit < self.bits() && self.bytes[bit / 8] & (1 << (bit % 8)) != 0
    }
    /// `uvc_clear_bit`.
    pub const fn clear(&mut self, bit: usize) {
        if bit < self.bits() {
            self.bytes[bit / 8] &= !(1 << (bit % 8));
        }
    }
    /// `memweight`: the number of set bits.
    #[must_use]
    pub fn weight(&self) -> u32 {
        self.bytes().iter().map(|b| b.count_ones()).sum()
    }
    /// The set bits, lowest first.
    pub fn iter(&self) -> impl Iterator<Item = u8> + '_ {
        (0..self.bits()).filter(|&i| self.test(i)).map(|i| i as u8)
    }
}

/// A fixed-capacity list of entity ids (`baSourceID`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Pins {
    ids: [u8; Pins::CAPACITY],
    n: u8,
    declared: u8,
}

impl Pins {
    /// Ids kept.
    pub const CAPACITY: usize = 8;

    /// No ids.
    pub const EMPTY: Self = Self {
        ids: [0; Self::CAPACITY],
        n: 0,
        declared: 0,
    };

    /// `count` ids at `off`.
    #[must_use]
    pub fn read<B: ByteSource + ?Sized>(b: &B, off: usize, count: usize) -> Self {
        let mut p = Self {
            ids: [0; Self::CAPACITY],
            n: count.min(Self::CAPACITY) as u8,
            declared: count.min(255) as u8,
        };
        b.read_into(off, &mut p.ids[..usize::from(p.n)]);
        p
    }
    /// One id.
    #[must_use]
    pub const fn one(id: u8) -> Self {
        let mut ids = [0; Self::CAPACITY];
        ids[0] = id;
        Self {
            ids,
            n: 1,
            declared: 1,
        }
    }
    /// The ids kept.
    #[must_use]
    pub fn ids(&self) -> &[u8] {
        &self.ids[..usize::from(self.n)]
    }
    /// The number declared (`bNrInPins`), which may exceed what is kept.
    #[must_use]
    pub const fn declared(&self) -> u8 {
        self.declared
    }
    /// The first id (`baSourceID[0]`), 0 when there is none.
    #[must_use]
    pub const fn first(&self) -> u8 {
        if self.n > 0 { self.ids[0] } else { 0 }
    }
    /// Replace the first id (`uvc_scan_chain_forward`'s re-link).
    pub const fn set_first(&mut self, id: u8) {
        if self.n > 0 {
            self.ids[0] = id;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn fourcc_and_guids() {
        assert_eq!(FourCc::YUYV.0, 0x5659_5559);
        assert_eq!(format_by_guid(&guid::FORMAT_YUY2), Some(FourCc::YUYV));
        assert_eq!(
            format_by_guid(&guid::FORMAT_YUY2_ISIGHT),
            Some(FourCc::YUYV)
        );
        assert_eq!(format_by_guid(&guid::FORMAT_H264), Some(FourCc::H264));
        assert_eq!(format_by_guid(&guid::FORMAT_INVI), Some(FourCc::Y10));
        assert_eq!(format_by_guid(&[0; 16]), None);
        assert_eq!(FORMATS.len(), 41);
        assert_eq!(std::format!("{:?}", FourCc::MJPEG), "MJPG");
    }

    #[test]
    fn bitmap_ops() {
        let mut m = Bitmap::from_bytes(&[0b1010_0001, 0x80, 0x01]);
        assert_eq!(m.weight(), 5);
        assert!(m.test(0) && m.test(5) && m.test(15) && m.test(16) && !m.test(1));
        assert!(!m.test(24) && !m.test(1000));
        m.clear(5);
        m.clear(99);
        assert_eq!(m.iter().collect::<std::vec::Vec<_>>(), [0, 7, 15, 16]);
        assert_eq!(Bitmap::from_bytes(&[0xff; 12]).weight(), 64);
    }

    proptest! {
        /// A view never reads outside its source and reads zero past
        /// its end.
        #[test]
        fn view_total(bytes in proptest::collection::vec(any::<u8>(), 0..40), off in 0usize..48, at in 0usize..64, n in 0usize..16) {
            let v = DescView::at(&bytes[..], off);
            prop_assert!(v.len() <= bytes.len().saturating_sub(off));
            let mut d = [0xaau8; 16];
            v.read_into(at, &mut d[..n]);
            for (i, b) in d[..n].iter().enumerate() {
                let want = if at + i < v.len() { bytes[off + at + i] } else { 0 };
                prop_assert_eq!(*b, want);
            }
        }
    }
}
