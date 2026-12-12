//! VideoControl interface descriptors (UVC 1.5 3.7): the class-specific
//! header and the terminals and units of the function's topology, decoded
//! with `uvc_parse_standard_control`'s and `uvc_parse_vendor_control`'s
//! length rules (`drivers/media/usb/uvc/uvc_driver.c`).
//!
//! Each parser takes one descriptor (its bLength bytes, a [`DescView`])
//! and returns `Ok(Some(_))`, `Ok(None)` where Linux skips the descriptor
//! (an invalid terminal type, "skipping"), or `Err(`[`Bad`]`)` where Linux
//! fails the whole probe (`-EINVAL`, "... error").

use hw::ByteSource;

use super::{Bitmap, DescView, Guid, Pins, guid};

/// `UVC_VC_HEADER`.
pub const HEADER: u8 = 0x01;
/// `UVC_VC_INPUT_TERMINAL`.
pub const INPUT_TERMINAL: u8 = 0x02;
/// `UVC_VC_OUTPUT_TERMINAL`.
pub const OUTPUT_TERMINAL: u8 = 0x03;
/// `UVC_VC_SELECTOR_UNIT`.
pub const SELECTOR_UNIT: u8 = 0x04;
/// `UVC_VC_PROCESSING_UNIT`.
pub const PROCESSING_UNIT: u8 = 0x05;
/// `UVC_VC_EXTENSION_UNIT`.
pub const EXTENSION_UNIT: u8 = 0x06;
/// `UVC_EP_INTERRUPT`: the class-specific interrupt endpoint descriptor.
pub const EP_INTERRUPT: u8 = 0x03;

/// Terminal types (UVC 1.5 B.1–B.4).
pub mod tt {
    /// `UVC_TT_VENDOR_SPECIFIC`.
    pub const VENDOR_SPECIFIC: u16 = 0x0100;
    /// `UVC_TT_STREAMING`.
    pub const STREAMING: u16 = 0x0101;
    /// `UVC_ITT_VENDOR_SPECIFIC`.
    pub const ITT_VENDOR_SPECIFIC: u16 = 0x0200;
    /// `UVC_ITT_CAMERA`.
    pub const ITT_CAMERA: u16 = 0x0201;
    /// `UVC_ITT_MEDIA_TRANSPORT_INPUT`.
    pub const ITT_MEDIA_TRANSPORT_INPUT: u16 = 0x0202;
    /// `UVC_OTT_VENDOR_SPECIFIC`.
    pub const OTT_VENDOR_SPECIFIC: u16 = 0x0300;
    /// `UVC_OTT_DISPLAY`.
    pub const OTT_DISPLAY: u16 = 0x0301;
    /// `UVC_OTT_MEDIA_TRANSPORT_OUTPUT`.
    pub const OTT_MEDIA_TRANSPORT_OUTPUT: u16 = 0x0302;
    /// `UVC_EXTERNAL_VENDOR_SPECIFIC`.
    pub const EXTERNAL_VENDOR_SPECIFIC: u16 = 0x0400;
    /// `UVC_COMPOSITE_CONNECTOR`.
    pub const COMPOSITE_CONNECTOR: u16 = 0x0401;
    /// `UVC_SVIDEO_CONNECTOR`.
    pub const SVIDEO_CONNECTOR: u16 = 0x0402;
    /// `UVC_COMPONENT_CONNECTOR`.
    pub const COMPONENT_CONNECTOR: u16 = 0x0403;
}

/// A VideoControl descriptor Linux refuses (the probe fails with
/// `-EINVAL`): which one, by subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Bad(pub u8);

/// Streaming interfaces a header keeps (`bInCollection`; Linux has no
/// limit, a camera has one to three).
pub const MAX_STREAMS: usize = 4;

/// VC interface header (UVC 1.5 3.7.2, `UVC_VC_HEADER`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Header {
    /// `bcdUVC` (`dev->uvc_version`).
    pub uvc_version: u16,
    /// `wTotalLength`.
    pub total_length: u16,
    /// `dwClockFrequency` (deprecated in 1.5; the probe control carries it).
    pub clock_frequency: u32,
    /// `baInterfaceNr[]`: the streaming interfaces (first [`MAX_STREAMS`]).
    pub interfaces: [u8; MAX_STREAMS],
    /// How many of `interfaces` are kept.
    pub n_interfaces: u8,
    /// `bInCollection` as declared.
    pub in_collection: u8,
}

impl Header {
    /// `UVC_VC_HEADER`: `bLength >= 12 + bInCollection`.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, Bad> {
        let n = if b.len() >= 12 { b.u8_at(11) } else { 0 };
        if b.len() < 12 + usize::from(n) {
            return Err(Bad(HEADER));
        }
        let mut h = Self {
            uvc_version: b.u16_at(3),
            total_length: b.u16_at(5),
            clock_frequency: b.u32_at(7),
            interfaces: [0; MAX_STREAMS],
            n_interfaces: 0,
            in_collection: n,
        };
        for i in 0..usize::from(n).min(MAX_STREAMS) {
            h.interfaces[i] = b.u8_at(12 + i);
            h.n_interfaces += 1;
        }
        Ok(h)
    }
    /// The streaming interface numbers kept.
    #[must_use]
    pub fn interfaces(&self) -> &[u8] {
        &self.interfaces[..usize::from(self.n_interfaces)]
    }
}

/// Camera terminal specifics (UVC 1.5 3.7.2.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Camera {
    /// `wObjectiveFocalLengthMin`.
    pub focal_length_min: u16,
    /// `wObjectiveFocalLengthMax`.
    pub focal_length_max: u16,
    /// `wOcularFocalLength`.
    pub ocular_focal_length: u16,
}

/// Input terminal (UVC 1.5 3.7.2.1), with the camera (3.7.2.3) and media
/// transport input specifics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InputTerminal {
    /// `bTerminalID`.
    pub id: u8,
    /// `wTerminalType`.
    pub kind: u16,
    /// `bAssocTerminal`.
    pub assoc: u8,
    /// `iTerminal`.
    pub name: u8,
    /// Camera terminal fields (`UVC_ITT_CAMERA`).
    pub camera: Option<Camera>,
    /// `bmControls` (camera and media transport terminals).
    pub controls: Bitmap,
    /// `bmTransportModes` (media transport terminals).
    pub transport_modes: Bitmap,
}

impl InputTerminal {
    /// `UVC_VC_INPUT_TERMINAL`. A terminal type whose high byte is zero
    /// (it would read as a unit) or with bit 15 set (the driver's
    /// direction flag) is skipped (`Ok(None)`).
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Option<Self>, Bad> {
        let bad = Bad(INPUT_TERMINAL);
        if b.len() < 8 {
            return Err(bad);
        }
        let kind = b.u16_at(4);
        if kind & 0x7f00 == 0 || kind & 0x8000 != 0 {
            return Ok(None);
        }
        let len = b.len();
        let (mut n, mut p, mut need) = (0usize, 0usize, 8usize);
        if kind == tt::ITT_CAMERA {
            n = if len >= 15 {
                usize::from(b.u8_at(14))
            } else {
                0
            };
            need = 15;
        } else if kind == tt::ITT_MEDIA_TRANSPORT_INPUT {
            n = if len >= 9 { usize::from(b.u8_at(8)) } else { 0 };
            p = if len >= 10 + n {
                usize::from(b.u8_at(9 + n))
            } else {
                0
            };
            need = 10;
        }
        if len < need + n + p {
            return Err(bad);
        }
        let mut t = Self {
            id: b.u8_at(3),
            kind,
            assoc: b.u8_at(6),
            name: b.u8_at(7),
            ..Self::default()
        };
        if kind == tt::ITT_CAMERA {
            t.camera = Some(Camera {
                focal_length_min: b.u16_at(8),
                focal_length_max: b.u16_at(10),
                ocular_focal_length: b.u16_at(12),
            });
            t.controls = Bitmap::read(b, 15, n);
        } else if kind == tt::ITT_MEDIA_TRANSPORT_INPUT {
            t.controls = Bitmap::read(b, 9, n);
            t.transport_modes = Bitmap::read(b, 10 + n, p);
        }
        Ok(Some(t))
    }
}

/// Output terminal (UVC 1.5 3.7.2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OutputTerminal {
    /// `bTerminalID`.
    pub id: u8,
    /// `wTerminalType`.
    pub kind: u16,
    /// `bAssocTerminal`.
    pub assoc: u8,
    /// `bSourceID`.
    pub source: u8,
    /// `iTerminal`.
    pub name: u8,
}

impl OutputTerminal {
    /// `UVC_VC_OUTPUT_TERMINAL`: at least 9 bytes; a type whose high byte
    /// is zero is skipped.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Option<Self>, Bad> {
        if b.len() < 9 {
            return Err(Bad(OUTPUT_TERMINAL));
        }
        let kind = b.u16_at(4);
        if kind & 0xff00 == 0 {
            return Ok(None);
        }
        Ok(Some(Self {
            id: b.u8_at(3),
            kind,
            assoc: b.u8_at(6),
            source: b.u8_at(7),
            name: b.u8_at(8),
        }))
    }
}

/// Selector unit (UVC 1.5 3.7.2.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SelectorUnit {
    /// `bUnitID`.
    pub id: u8,
    /// `baSourceID[]`.
    pub sources: Pins,
    /// `iSelector`.
    pub name: u8,
}

impl SelectorUnit {
    /// `UVC_VC_SELECTOR_UNIT`: `bLength >= 6 + bNrInPins`.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, Bad> {
        let p = if b.len() >= 5 {
            usize::from(b.u8_at(4))
        } else {
            0
        };
        if b.len() < 5 || b.len() < 6 + p {
            return Err(Bad(SELECTOR_UNIT));
        }
        Ok(Self {
            id: b.u8_at(3),
            sources: Pins::read(b, 5, p),
            name: b.u8_at(5 + p),
        })
    }
}

/// Processing unit (UVC 1.5 3.7.2.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ProcessingUnit {
    /// `bUnitID`.
    pub id: u8,
    /// `bSourceID`.
    pub source: u8,
    /// `wMaxMultiplier`.
    pub max_multiplier: u16,
    /// `bmControls` (`bControlSize` bytes).
    pub controls: Bitmap,
    /// `iProcessing`.
    pub name: u8,
    /// `bmVideoStandards` (UVC 1.1 and later; 0 before).
    pub video_standards: u8,
}

impl ProcessingUnit {
    /// `UVC_VC_PROCESSING_UNIT`: `bLength >= 9 + bControlSize` for UVC
    /// 1.0, `10 + bControlSize` from 1.1 (`bmVideoStandards`), the version
    /// being the header's `bcdUVC`.
    pub fn parse<B: ByteSource + ?Sized>(b: &B, uvc_version: u16) -> Result<Self, Bad> {
        let n = if b.len() >= 8 {
            usize::from(b.u8_at(7))
        } else {
            0
        };
        let p = if uvc_version >= 0x0110 { 10 } else { 9 };
        if b.len() < p + n {
            return Err(Bad(PROCESSING_UNIT));
        }
        Ok(Self {
            id: b.u8_at(3),
            source: b.u8_at(4),
            max_multiplier: b.u16_at(5),
            controls: Bitmap::read(b, 8, n),
            name: b.u8_at(8 + n),
            video_standards: if uvc_version >= 0x0110 {
                b.u8_at(9 + n)
            } else {
                0
            },
        })
    }
}

/// Extension unit (UVC 1.5 3.7.2.7), or Logitech's vendor extension unit
/// (`bmControlsType` after the controls).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ExtensionUnit {
    /// `bUnitID`.
    pub id: u8,
    /// `guidExtensionCode`.
    pub guid: Guid,
    /// `bNumControls`.
    pub num_controls: u8,
    /// `baSourceID[]`.
    pub sources: Pins,
    /// `bmControls` (`bControlSize` bytes).
    pub controls: Bitmap,
    /// Logitech LXU `bmControlsType` (absolute/relative); empty otherwise.
    pub controls_type: Bitmap,
    /// `iExtension`.
    pub name: u8,
}

impl ExtensionUnit {
    /// `UVC_VC_EXTENSION_UNIT`: `bLength >= 24 + bNrInPins + bControlSize`.
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Result<Self, Bad> {
        let len = b.len();
        let p = if len >= 22 {
            usize::from(b.u8_at(21))
        } else {
            0
        };
        let n = if len >= 24 + p {
            usize::from(b.u8_at(22 + p))
        } else {
            0
        };
        if len < 24 + p + n {
            return Err(Bad(EXTENSION_UNIT));
        }
        let mut g = [0u8; 16];
        b.read_into(4, &mut g);
        Ok(Self {
            id: b.u8_at(3),
            guid: g,
            num_controls: b.u8_at(20),
            sources: Pins::read(b, 22, p),
            controls: Bitmap::read(b, 23 + p, n),
            controls_type: Bitmap::default(),
            name: b.u8_at(23 + p + n),
        })
    }

    /// `uvc_parse_vendor_control` for Logitech (`idVendor == 0x046d`): a
    /// descriptor of type 0x41 subtype 0x01 is an LXU, `24 + p + 2n` bytes
    /// with `bmControlsType` after `bmControls`. `None` when the
    /// descriptor is not an LXU or is too short (Linux then handles it as
    /// a standard descriptor or ignores it: "EXTENSION_UNIT error").
    pub fn parse_logitech<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        let len = b.len();
        if len < 3 || b.u8_at(1) != 0x41 || b.u8_at(2) != 0x01 {
            return None;
        }
        let p = if len >= 22 {
            usize::from(b.u8_at(21))
        } else {
            0
        };
        let n = if len >= 25 + p {
            usize::from(b.u8_at(22 + p))
        } else {
            0
        };
        if len < 25 + p + 2 * n {
            return None;
        }
        let mut g = [0u8; 16];
        b.read_into(4, &mut g);
        Some(Self {
            id: b.u8_at(3),
            guid: g,
            num_controls: b.u8_at(20),
            sources: Pins::read(b, 22, p),
            controls: Bitmap::read(b, 23 + p, n),
            controls_type: Bitmap::read(b, 23 + p + n, n),
            name: b.u8_at(24 + p + 2 * n),
        })
    }
}

/// A parsed VideoControl class descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Descriptor {
    /// `UVC_VC_HEADER`.
    Header(Header),
    /// `UVC_VC_INPUT_TERMINAL`.
    InputTerminal(InputTerminal),
    /// `UVC_VC_OUTPUT_TERMINAL`.
    OutputTerminal(OutputTerminal),
    /// `UVC_VC_SELECTOR_UNIT`.
    Selector(SelectorUnit),
    /// `UVC_VC_PROCESSING_UNIT`.
    Processing(ProcessingUnit),
    /// `UVC_VC_EXTENSION_UNIT` (or a Logitech LXU).
    Extension(ExtensionUnit),
}

/// `uvc_parse_standard_control` for one CS_INTERFACE descriptor (its
/// bLength bytes): `Ok(None)` for a skipped terminal or an unknown
/// subtype ("Found an unknown CS_INTERFACE descriptor").
pub fn parse<B: ByteSource + ?Sized>(b: &B, uvc_version: u16) -> Result<Option<Descriptor>, Bad> {
    if b.len() < 3 {
        return Ok(None);
    }
    Ok(match b.u8_at(2) {
        HEADER => Some(Descriptor::Header(Header::parse(b)?)),
        INPUT_TERMINAL => InputTerminal::parse(b)?.map(Descriptor::InputTerminal),
        OUTPUT_TERMINAL => OutputTerminal::parse(b)?.map(Descriptor::OutputTerminal),
        SELECTOR_UNIT => Some(Descriptor::Selector(SelectorUnit::parse(b)?)),
        PROCESSING_UNIT => Some(Descriptor::Processing(ProcessingUnit::parse(
            b,
            uvc_version,
        )?)),
        EXTENSION_UNIT => Some(Descriptor::Extension(ExtensionUnit::parse(b)?)),
        _ => None,
    })
}

/// The GUID Linux gives an entity (`uvc_alloc_new_entity`): the camera,
/// media transport input and processing unit GUIDs for those types, the
/// extension unit's own, zero otherwise.
#[must_use]
pub const fn entity_guid(d: &Descriptor) -> Guid {
    match d {
        Descriptor::InputTerminal(t) if t.kind == tt::ITT_CAMERA => guid::UVC_CAMERA,
        Descriptor::InputTerminal(t) if t.kind == tt::ITT_MEDIA_TRANSPORT_INPUT => {
            guid::UVC_MEDIA_TRANSPORT_INPUT
        }
        Descriptor::Processing(_) => guid::UVC_PROCESSING,
        Descriptor::Extension(x) => x.guid,
        _ => [0; 16],
    }
}

/// The class-specific interrupt endpoint (UVC 1.5 3.8.2.2): `wMaxTransferSize`.
#[must_use]
pub fn interrupt_endpoint<B: ByteSource + ?Sized>(b: &B) -> Option<u16> {
    (b.len() >= 5 && b.u8_at(1) == super::DT_CS_ENDPOINT && b.u8_at(2) == EP_INTERRUPT)
        .then(|| b.u16_at(3))
}

/// [`parse`] over the descriptor at `off` in `blob`.
pub fn parse_at<B: ByteSource + ?Sized>(
    blob: &B,
    off: usize,
    uvc_version: u16,
) -> Result<Option<Descriptor>, Bad> {
    parse(&DescView::at(blob, off), uvc_version)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn camera(id: u8, controls: &[u8]) -> std::vec::Vec<u8> {
        let mut v = std::vec![
            0,
            0x24,
            INPUT_TERMINAL,
            id,
            0x01,
            0x02,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0
        ];
        v.push(controls.len() as u8);
        v.extend_from_slice(controls);
        v[0] = v.len() as u8;
        v
    }

    #[test]
    fn linux_length_rules() {
        let c = camera(1, &[0x0a, 0x00, 0x02]);
        let Ok(Some(Descriptor::InputTerminal(t))) = parse(&c[..], 0x0110) else {
            panic!()
        };
        assert_eq!((t.id, t.kind), (1, tt::ITT_CAMERA));
        assert!(t.controls.test(1) && t.controls.test(3) && t.controls.test(17));
        assert_eq!(parse(&c[..c.len() - 1], 0x0110), Err(Bad(INPUT_TERMINAL)));
        // A type with a zero high byte, or bit 15 set, is skipped.
        let mut u = camera(1, &[]);
        u[5] = 0;
        assert_eq!(parse(&u[..], 0x0110), Ok(None));
        u[5] = 0x82;
        assert_eq!(parse(&u[..], 0x0110), Ok(None));
        // Processing unit: 9 + n for 1.0, 10 + n for 1.1.
        let pu = [11u8, 0x24, PROCESSING_UNIT, 2, 1, 0, 0, 1, 0x7f, 0, 0];
        assert!(parse(&pu[..], 0x0110).unwrap().is_some());
        assert_eq!(parse(&pu[..10], 0x0110), Err(Bad(PROCESSING_UNIT)));
        assert!(parse(&pu[..10], 0x0100).unwrap().is_some());
        // Header with two streaming interfaces.
        let h = [
            14u8, 0x24, HEADER, 0x10, 0x01, 50, 0, 0x80, 0x8d, 0x5b, 0, 2, 1, 2,
        ];
        let Ok(Some(Descriptor::Header(h))) = parse(&h[..], 0) else {
            panic!()
        };
        assert_eq!((h.uvc_version, h.clock_frequency), (0x0110, 6_000_000));
        assert_eq!(h.interfaces(), [1, 2]);
    }

    #[test]
    fn logitech_lxu() {
        let mut d = std::vec![0u8; 25 + 1 + 2 * 2];
        d[0] = d.len() as u8;
        d[1] = 0x41;
        d[2] = 0x01;
        d[3] = 9;
        d[21] = 1;
        d[22] = 3;
        d[23] = 2;
        let x = ExtensionUnit::parse_logitech(&d[..]).unwrap();
        assert_eq!((x.id, x.sources.ids()), (9, &[3u8][..]));
        assert_eq!(x.controls.size(), 2);
        assert!(ExtensionUnit::parse_logitech(&d[..d.len() - 1]).is_none());
    }

    proptest! {
        /// Every parser is total on arbitrary bytes, and what it accepts
        /// keeps Linux's minimum lengths.
        #[test]
        fn parsers_total(bytes in proptest::collection::vec(any::<u8>(), 0..64), ver in prop_oneof![Just(0x0100u16), Just(0x0110), Just(0x0150)]) {
            let v = DescView::at(&bytes[..], 0);
            if let Ok(Some(d)) = parse(&v, ver) {
                let need = match d {
                    Descriptor::Header(h) => 12 + usize::from(h.in_collection),
                    Descriptor::InputTerminal(_) => 8,
                    Descriptor::OutputTerminal(_) => 9,
                    Descriptor::Selector(s) => 6 + usize::from(s.sources.declared()),
                    Descriptor::Processing(p) => 9 + usize::from(p.controls.size()),
                    Descriptor::Extension(x) => 24 + usize::from(x.sources.declared()) + usize::from(x.controls.size()),
                };
                prop_assert!(v.len() >= need);
            }
            let _ = ExtensionUnit::parse_logitech(&v);
            let _ = interrupt_endpoint(&v);
        }
    }
}
