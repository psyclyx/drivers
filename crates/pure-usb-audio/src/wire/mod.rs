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

use pure_hw::ByteSource;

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

/// Linux `snd_usb_find_desc`: the offset of the first descriptor of type
/// `dtype` in `src[range]` that starts after `after`. The walk stops at a
/// descriptor shorter than 2 bytes or one running past the range end.
#[must_use]
pub fn find_desc<B: ByteSource + ?Sized>(
    src: &B,
    range: Range<usize>,
    after: Option<usize>,
    dtype: u8,
) -> Option<usize> {
    let end = range.end.min(src.len());
    let mut p = range.start;
    while p < end {
        if p + 1 >= end {
            return None;
        }
        let len = usize::from(src.u8_at(p));
        if len < 2 {
            return None;
        }
        let next = p + len;
        if next > end {
            return None;
        }
        if src.u8_at(p + 1) == dtype && after.is_none_or(|a| p > a) {
            return Some(p);
        }
        p = next;
    }
    None
}

/// Linux `snd_usb_find_csint_desc`: the next CS_INTERFACE descriptor of
/// subtype `subtype` (bLength at least 3) after `after`.
#[must_use]
pub fn find_csint_desc<B: ByteSource + ?Sized>(
    src: &B,
    range: Range<usize>,
    after: Option<usize>,
    subtype: u8,
) -> Option<usize> {
    let mut after = after;
    while let Some(p) = find_desc(src, range.clone(), after, DT_CS_INTERFACE) {
        if src.u8_at(p) >= 3 && src.u8_at(p + 2) == subtype {
            return Some(p);
        }
        after = Some(p);
    }
    None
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

    #[test]
    fn find_walks_and_stops() {
        let b = [3u8, 0x24, 1, 4, 0x24, 2, 9, 2, 0, 0x24];
        assert_eq!(find_desc(&b[..], 0..10, None, 0x24), Some(0));
        assert_eq!(find_desc(&b[..], 0..10, Some(0), 0x24), Some(3));
        assert_eq!(find_csint_desc(&b[..], 0..10, None, 2), Some(3));
        // The third descriptor runs past the end: the walk stops.
        assert_eq!(find_desc(&b[..], 0..10, Some(3), 0x24), None);
        assert_eq!(find_desc(&[1u8, 0x24][..], 0..2, None, 0x24), None);
        assert_eq!(Uac::from_protocol(0x20), Some(Uac::V2));
        assert_eq!(Uac::from_protocol(7), Some(Uac::V1));
        assert_eq!(Uac::from_protocol(0x30), None);
        assert_eq!(u24_at(&[0x80u8, 0xbb, 0][..], 0), 48000);
    }

    proptest! {
        /// The walk is total on arbitrary bytes and only reports offsets of
        /// in-range descriptors of the type asked for, in increasing order.
        #[test]
        fn find_desc_total(bytes in proptest::collection::vec(any::<u8>(), 0..64), ty in 0u8..8) {
            let mut after = None;
            let mut seen = Vec::new();
            while let Some(p) = find_desc(&bytes[..], 0..bytes.len(), after, ty) {
                prop_assert!(p + usize::from(bytes[p]) <= bytes.len());
                prop_assert_eq!(bytes[p + 1], ty);
                if let Some(a) = after { prop_assert!(p > a); }
                seen.push(p);
                after = Some(p);
            }
            prop_assert!(seen.len() <= bytes.len() / 2);
        }
    }
}
