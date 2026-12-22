//! On-the-wire data of the USB Audio Device Class, releases 1.0 and 2.0:
//! class-specific descriptors, class requests and feedback values. Pure
//! decode (and, for the request side, encode) over
//! [`ByteSource`], usable on its own by a reader of a
//! descriptor dump or a fuzzer.
//!
//! Layouts and constants follow `include/uapi/linux/usb/audio.h` and
//! `include/linux/usb/audio-v2.h`; names match the Linux `#define`s.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`ac`] | AudioControl interface: headers, terminals, feature/mixer/selector units, clock source/selector/multiplier. |
//! | [`stream`] | AudioStreaming interface: AS general, format type I/II/III, the class-specific isochronous endpoint, sample-rate tables and range blocks. |
//! | [`request`] | Class requests (SET_CUR/GET_CUR/GET_RANGE) for UAC1 endpoints and UAC2 clock entities, and their decoder. |
//! | [`feedback`] | Explicit feedback values (10.14 and 16.16) and the Q16.16 nominal-rate conversions. |

use core::ops::Range;

use hw::ByteSource;
use usb::wire::ch9::{DescriptorHeader, DescriptorHeaders};

pub mod ac;
pub mod feedback;
pub mod request;
pub mod stream;

/// `USB_CLASS_AUDIO`.
pub const CLASS_AUDIO: u8 = 0x01;
/// `USB_CLASS_VENDOR_SPEC`.
pub const CLASS_VENDOR_SPEC: u8 = 0xff;
/// `USB_SUBCLASS_AUDIOCONTROL`.
pub const SUBCLASS_AUDIOCONTROL: u8 = 0x01;
/// `USB_SUBCLASS_AUDIOSTREAMING`.
pub const SUBCLASS_AUDIOSTREAMING: u8 = 0x02;
/// `USB_SUBCLASS_MIDISTREAMING`.
pub const SUBCLASS_MIDISTREAMING: u8 = 0x03;
/// `USB_SUBCLASS_VENDOR_SPEC`.
pub const SUBCLASS_VENDOR_SPEC: u8 = 0xff;

/// `UAC_VERSION_1` (bInterfaceProtocol).
pub const UAC_VERSION_1: u8 = 0x00;
/// `UAC_VERSION_2`.
pub const UAC_VERSION_2: u8 = 0x20;
/// `UAC_VERSION_3`.
pub const UAC_VERSION_3: u8 = 0x30;

/// `USB_DT_CS_INTERFACE`.
pub const DT_CS_INTERFACE: u8 = 0x24;
/// `USB_DT_CS_ENDPOINT`.
pub const DT_CS_ENDPOINT: u8 = 0x25;
/// `USB_DT_ENDPOINT`.
pub const DT_ENDPOINT: u8 = 0x05;
/// `USB_DT_ENDPOINT_AUDIO_SIZE`: the 9-byte endpoint with bRefresh and
/// bSynchAddress.
pub const DT_ENDPOINT_AUDIO_SIZE: u8 = 9;

/// Which release of the class a function speaks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Uac {
    /// Audio 1.0 (`UAC_VERSION_1`).
    V1,
    /// Audio 2.0 (`UAC_VERSION_2`).
    V2,
}

impl Uac {
    /// From bInterfaceProtocol the way `snd_usb_create_streams` and
    /// `__snd_usb_parse_audio_interface` read it: an unknown protocol is
    /// "assuming v1"; UAC3 (`0x30`) is `None` (not implemented here).
    #[must_use]
    pub const fn from_protocol(protocol: u8) -> Option<Self> {
        match protocol {
            UAC_VERSION_2 => Some(Self::V2),
            UAC_VERSION_3 => None,
            _ => Some(Self::V1),
        }
    }
    /// The bInterfaceProtocol value.
    #[must_use]
    pub const fn protocol(self) -> u8 {
        match self {
            Self::V1 => UAC_VERSION_1,
            Self::V2 => UAC_VERSION_2,
        }
    }
}

/// Linux `snd_usb_find_csint_desc`, every match in order: the
/// CS_INTERFACE descriptors of `subtype` (bLength at least 3) in
/// `src[range]`, over the USB core's descriptor walk
/// ([`DescriptorHeaders`], `snd_usb_find_desc`'s rules: it stops at a
/// descriptor shorter than 2 bytes or running past the range).
pub fn cs_interface<B: ByteSource + ?Sized>(
    src: &B,
    range: Range<usize>,
    subtype: u8,
) -> impl Iterator<Item = DescriptorHeader> + '_ {
    DescriptorHeaders::in_range(src, range).filter(move |h| is_cs_interface(src, h, subtype))
}

/// Is this a CS_INTERFACE descriptor of `subtype`?
pub(crate) fn is_cs_interface<B: ByteSource + ?Sized>(
    src: &B,
    h: &DescriptorHeader,
    subtype: u8,
) -> bool {
    h.kind == DT_CS_INTERFACE && h.len >= 3 && h.subtype(src) == subtype
}

/// The bytes of the descriptor at `off` (its bLength, clamped to the
/// source) as a sub-view, so a parser sees only its own descriptor.
#[derive(Debug, Clone, Copy)]
pub struct DescView<'a, B: ?Sized> {
    src: &'a B,
    off: usize,
    len: usize,
}

impl<'a, B: ByteSource + ?Sized> DescView<'a, B> {
    /// The descriptor starting at `off`.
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
}

impl<B: ByteSource + ?Sized> ByteSource for DescView<'_, B> {
    #[inline]
    fn len(&self) -> usize {
        self.len
    }
    #[inline]
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.src.read_into(self.off + offset, dst);
    }
}

/// Little-endian 24-bit value (`combine_triple`).
#[inline]
#[must_use]
pub fn u24_at<B: ByteSource + ?Sized>(b: &B, off: usize) -> u32 {
    u32::from(b.u8_at(off)) | u32::from(b.u8_at(off + 1)) << 8 | u32::from(b.u8_at(off + 2)) << 16
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// `snd_usb_find_csint_desc` transcribed: every CS_INTERFACE
    /// descriptor of `subtype` with bLength >= 3, walking until a
    /// descriptor is shorter than 2 bytes or runs past the end.
    fn linux_csint(b: &[u8], subtype: u8) -> Vec<usize> {
        let (mut p, mut out) = (0, Vec::new());
        while p + 1 < b.len() {
            let len = usize::from(b[p]);
            if len < 2 || p + len > b.len() {
                break;
            }
            if b[p + 1] == DT_CS_INTERFACE && len >= 3 && b[p + 2] == subtype {
                out.push(p);
            }
            p += len;
        }
        out
    }

    #[test]
    fn walks_and_stops() {
        let b = [3u8, 0x24, 1, 4, 0x24, 2, 9, 2, 0, 0x24];
        let found: Vec<usize> = cs_interface(&b[..], 0..10, 2).map(|h| h.offset).collect();
        // The third descriptor runs past the end: the walk stops.
        assert_eq!(found, [3]);
        assert_eq!(
            cs_interface(&b[..], 0..10, 1).next().map(|h| h.offset),
            Some(0)
        );
        assert_eq!(cs_interface(&[2u8, 0x24][..], 0..2, 0).next(), None);
        assert_eq!(Uac::from_protocol(0x20), Some(Uac::V2));
        assert_eq!(Uac::from_protocol(7), Some(Uac::V1));
        assert_eq!(Uac::from_protocol(0x30), None);
        assert_eq!(u24_at(&[0x80u8, 0xbb, 0][..], 0), 48000);
    }

    proptest! {
        /// `cs_interface` over the core's walk finds exactly what Linux's
        /// `snd_usb_find_csint_desc` loop finds, on arbitrary bytes.
        #[test]
        fn cs_interface_matches_linux(
            mut bytes in proptest::collection::vec(any::<u8>(), 0..64),
            kinds in proptest::collection::vec(any::<bool>(), 64),
            subtype in 0u8..4,
        ) {
            // Make CS_INTERFACE common so matches happen.
            for (i, k) in kinds.iter().enumerate() {
                if *k && i + 1 < bytes.len() { bytes[i + 1] = DT_CS_INTERFACE; }
            }
            let got: Vec<usize> = cs_interface(&bytes[..], 0..bytes.len(), subtype).map(|h| h.offset).collect();
            prop_assert_eq!(got, linux_csint(&bytes, subtype));
        }
    }
}
