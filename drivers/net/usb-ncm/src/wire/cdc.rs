//! CDC class codes, functional descriptors, class requests and
//! notifications as NCM uses them (`include/uapi/linux/usb/cdc.h`;
//! CDC 1.2, ECM 1.2, NCM 1.0), with Linux's `cdc_parse_cdc_header`
//! (`drivers/usb/core/message.c`) and the MAC string decode of
//! `usbnet_get_ethernet_addr` (`drivers/net/usb/usbnet.c`).

use core::ops::Range;

use hw::ByteSource;
use usb::DescriptorHeaders;
use usb::wire::ch9::{
    DIR_IN, DIR_OUT, DescriptorHeader, RECIP_INTERFACE, SetupPacket, TYPE_CLASS, descriptor,
};

/// Interface subclasses and protocols (`USB_CDC_SUBCLASS_*`, `USB_CDC_*_PROTO_*`).
pub mod class {
    /// `USB_CDC_SUBCLASS_ETHERNET` (ECM).
    pub const SUBCLASS_ETHERNET: u8 = 0x06;
    /// `USB_CDC_SUBCLASS_NCM`.
    pub const SUBCLASS_NCM: u8 = 0x0d;
    /// `USB_CDC_SUBCLASS_MBIM`.
    pub const SUBCLASS_MBIM: u8 = 0x0e;
    /// `USB_CDC_PROTO_NONE`.
    pub const PROTO_NONE: u8 = 0;
    /// `USB_CDC_NCM_PROTO_NTB`: the NCM data interface protocol.
    pub const NCM_PROTO_NTB: u8 = 1;
    /// `USB_CDC_MBIM_PROTO_NTB`.
    pub const MBIM_PROTO_NTB: u8 = 2;
}

/// Functional descriptor subtypes (`USB_CDC_*_TYPE`).
pub mod subtype {
    /// `USB_CDC_HEADER_TYPE`.
    pub const HEADER: u8 = 0x00;
    /// `USB_CDC_CALL_MANAGEMENT_TYPE`.
    pub const CALL_MANAGEMENT: u8 = 0x01;
    /// `USB_CDC_ACM_TYPE`.
    pub const ACM: u8 = 0x02;
    /// `USB_CDC_UNION_TYPE`.
    pub const UNION: u8 = 0x06;
    /// `USB_CDC_COUNTRY_TYPE`.
    pub const COUNTRY: u8 = 0x07;
    /// `USB_CDC_NETWORK_TERMINAL_TYPE`.
    pub const NETWORK_TERMINAL: u8 = 0x0a;
    /// `USB_CDC_ETHERNET_TYPE`.
    pub const ETHERNET: u8 = 0x0f;
    /// `USB_CDC_MDLM_TYPE`.
    pub const MDLM: u8 = 0x12;
    /// `USB_CDC_MDLM_DETAIL_TYPE`.
    pub const MDLM_DETAIL: u8 = 0x13;
    /// `USB_CDC_DMM_TYPE`.
    pub const DMM: u8 = 0x14;
    /// `USB_CDC_NCM_TYPE`.
    pub const NCM: u8 = 0x1a;
    /// `USB_CDC_MBIM_TYPE`.
    pub const MBIM: u8 = 0x1b;
    /// `USB_CDC_MBIM_EXTENDED_TYPE`.
    pub const MBIM_EXTENDED: u8 = 0x1c;
}

/// Class requests (`USB_CDC_*`).
pub mod request {
    /// `USB_CDC_SET_ETHERNET_PACKET_FILTER`.
    pub const SET_ETHERNET_PACKET_FILTER: u8 = 0x43;
    /// `USB_CDC_GET_NTB_PARAMETERS`.
    pub const GET_NTB_PARAMETERS: u8 = 0x80;
    /// `USB_CDC_GET_NET_ADDRESS`.
    pub const GET_NET_ADDRESS: u8 = 0x81;
    /// `USB_CDC_SET_NET_ADDRESS`.
    pub const SET_NET_ADDRESS: u8 = 0x82;
    /// `USB_CDC_GET_NTB_FORMAT`.
    pub const GET_NTB_FORMAT: u8 = 0x83;
    /// `USB_CDC_SET_NTB_FORMAT`.
    pub const SET_NTB_FORMAT: u8 = 0x84;
    /// `USB_CDC_GET_NTB_INPUT_SIZE`.
    pub const GET_NTB_INPUT_SIZE: u8 = 0x85;
    /// `USB_CDC_SET_NTB_INPUT_SIZE`.
    pub const SET_NTB_INPUT_SIZE: u8 = 0x86;
    /// `USB_CDC_GET_MAX_DATAGRAM_SIZE`.
    pub const GET_MAX_DATAGRAM_SIZE: u8 = 0x87;
    /// `USB_CDC_SET_MAX_DATAGRAM_SIZE`.
    pub const SET_MAX_DATAGRAM_SIZE: u8 = 0x88;
    /// `USB_CDC_GET_CRC_MODE`.
    pub const GET_CRC_MODE: u8 = 0x89;
    /// `USB_CDC_SET_CRC_MODE`.
    pub const SET_CRC_MODE: u8 = 0x8a;
}

/// `bmNetworkCapabilities` of the NCM functional descriptor
/// (`USB_CDC_NCM_NCAP_*`).
pub mod ncap {
    /// SET_ETHERNET_PACKET_FILTER and friends.
    pub const ETH_FILTER: u8 = 1 << 0;
    /// GET/SET_NET_ADDRESS.
    pub const NET_ADDRESS: u8 = 1 << 1;
    /// Encapsulated commands.
    pub const ENCAP_COMMAND: u8 = 1 << 2;
    /// GET/SET_MAX_DATAGRAM_SIZE.
    pub const MAX_DATAGRAM_SIZE: u8 = 1 << 3;
    /// GET/SET_CRC_MODE.
    pub const CRC_MODE: u8 = 1 << 4;
    /// The 8-byte GET/SET_NTB_INPUT_SIZE form.
    pub const NTB_INPUT_SIZE: u8 = 1 << 5;
}

/// SET_ETHERNET_PACKET_FILTER bits (`USB_CDC_PACKET_TYPE_*`).
pub mod packet_filter {
    /// Promiscuous.
    pub const PROMISCUOUS: u16 = 1 << 0;
    /// Every multicast (no filter).
    pub const ALL_MULTICAST: u16 = 1 << 1;
    /// Directed.
    pub const DIRECTED: u16 = 1 << 2;
    /// Broadcast.
    pub const BROADCAST: u16 = 1 << 3;
    /// Filtered multicast.
    pub const MULTICAST: u16 = 1 << 4;
}

/// Notification codes (`USB_CDC_NOTIFY_*`).
pub mod notify {
    /// NETWORK_CONNECTION: `wValue` 1 connected, 0 disconnected.
    pub const NETWORK_CONNECTION: u8 = 0x00;
    /// RESPONSE_AVAILABLE.
    pub const RESPONSE_AVAILABLE: u8 = 0x01;
    /// SERIAL_STATE.
    pub const SERIAL_STATE: u8 = 0x20;
    /// CONNECTION_SPEED_CHANGE: an 8-byte payload follows.
    pub const SPEED_CHANGE: u8 = 0x2a;
}

/// `USB_CDC_NCM_CRC_NOT_APPENDED`.
pub const CRC_NOT_APPENDED: u16 = 0;
/// `USB_CDC_NCM_CRC_APPENDED`.
pub const CRC_APPENDED: u16 = 1;

/// `struct usb_cdc_header_desc` (5 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HeaderDesc {
    /// bcdCDC.
    pub bcd_cdc: u16,
}

/// `struct usb_cdc_union_desc` (the first slave only, as Linux uses it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct UnionDesc {
    /// bMasterInterface0: the communication interface.
    pub master: u8,
    /// bSlaveInterface0: the data interface.
    pub slave: u8,
}

/// `struct usb_cdc_ether_desc` (13 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct EtherDesc {
    /// iMACAddress: the string holding the MAC as 12 hex digits.
    pub mac_string: u8,
    /// bmEthernetStatistics.
    pub statistics: u32,
    /// wMaxSegmentSize: the largest Ethernet frame, header included.
    pub max_segment_size: u16,
    /// wNumberMCFilters.
    pub mc_filters: u16,
    /// bNumberPowerFilters.
    pub power_filters: u8,
}

impl EtherDesc {
    /// bLength.
    pub const SIZE: usize = 13;
    /// Encode (a device's job).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let s = self.statistics.to_le_bytes();
        let m = self.max_segment_size.to_le_bytes();
        let f = self.mc_filters.to_le_bytes();
        [
            Self::SIZE as u8,
            descriptor::CS_INTERFACE,
            subtype::ETHERNET,
            self.mac_string,
            s[0],
            s[1],
            s[2],
            s[3],
            m[0],
            m[1],
            f[0],
            f[1],
            self.power_filters,
        ]
    }
}

/// `struct usb_cdc_ncm_desc` (6 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NcmDesc {
    /// bcdNcmVersion.
    pub bcd_ncm: u16,
    /// bmNetworkCapabilities ([`ncap`]).
    pub capabilities: u8,
}

impl NcmDesc {
    /// bLength.
    pub const SIZE: usize = 6;
}

/// What `cdc_parse_cdc_header` collects from a communication interface's
/// class-specific descriptors (`struct usb_cdc_parsed_header`, the
/// members NCM looks at).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct CdcHeader {
    /// The header functional descriptor.
    pub header: Option<HeaderDesc>,
    /// The first union descriptor (later ones are ignored).
    pub union_desc: Option<UnionDesc>,
    /// The Ethernet networking functional descriptor.
    pub ether: Option<EtherDesc>,
    /// The NCM functional descriptor (the last one seen).
    pub ncm: Option<NcmDesc>,
    /// An MBIM functional descriptor was present.
    pub mbim: bool,
    /// Descriptors recognised (`cdc_parse_cdc_header`'s return value).
    pub count: u16,
    /// Bytes skipped as garbage (zero-length or non-CS_INTERFACE entries).
    pub garbage: u16,
    /// The walk stopped at a descriptor longer than the buffer or shorter
    /// than 3 bytes ("invalid descriptor buffer length").
    pub truncated: bool,
}

/// A second header, Ethernet, MDLM or MDLM-detail descriptor
/// (`cdc_parse_cdc_header` returns `-EINVAL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DuplicateDescriptor(pub u8);

/// `cdc_parse_cdc_header` over `range` of `src`: walk the class
/// descriptors with [`usb::DescriptorHeaders`] in its CDC mode (a zero
/// byte is "garbage", a descriptor shorter than 3 bytes or running past
/// the range is "invalid descriptor buffer length" and stops the walk),
/// skip non-`CS_INTERFACE` entries as garbage, keep the first union and
/// the unique header/Ethernet descriptors. Bounded: each step consumes at
/// least one byte of the range.
pub fn parse_cdc_header<B: ByteSource + ?Sized>(
    src: &B,
    range: Range<usize>,
) -> Result<CdcHeader, DuplicateDescriptor> {
    let mut seen = Seen::default();
    let mut walk = DescriptorHeaders::in_range(src, range).skipping_zero_bytes(3);
    for d in walk.by_ref() {
        seen.take(src, &d)?;
    }
    let mut h = seen.header;
    h.garbage = walk.garbage().saturating_add(seen.skipped);
    h.truncated = walk.stopped_early();
    Ok(h)
}

/// What the walk has found so far.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Seen {
    pub(crate) header: CdcHeader,
    pub(crate) mdlm: bool,
    pub(crate) detail: bool,
    pub(crate) skipped: u16,
}

impl Seen {
    /// The next descriptor, all of it in `src`.
    pub(crate) fn take<B: ByteSource + ?Sized>(
        &mut self,
        src: &B,
        d: &DescriptorHeader,
    ) -> Result<(), DuplicateDescriptor> {
        let Self {
            header: h,
            mdlm,
            detail,
            skipped,
        } = self;
        let elength = usize::from(d.len);
        if d.kind != descriptor::CS_INTERFACE {
            // "skipping garbage"
            *skipped = skipped.saturating_add(1);
            return Ok(());
        }
        let at = d.offset;
        let b = |i: usize| src.u8_at(at + i);
        let w = |i: usize| u16::from_le_bytes([b(i), b(i + 1)]);
        let recognised = match b(2) {
            subtype::UNION if elength >= 5 => {
                if h.union_desc.is_none() {
                    h.union_desc = Some(UnionDesc {
                        master: b(3),
                        slave: b(4),
                    });
                    true
                } else {
                    // "More than one union descriptor, skipping ..."
                    false
                }
            }
            subtype::COUNTRY if elength >= 6 => true,
            subtype::HEADER if elength == 5 => {
                if h.header.is_some() {
                    return Err(DuplicateDescriptor(subtype::HEADER));
                }
                h.header = Some(HeaderDesc { bcd_cdc: w(3) });
                true
            }
            subtype::ACM if elength >= 4 => true,
            subtype::ETHERNET if elength == EtherDesc::SIZE => {
                if h.ether.is_some() {
                    return Err(DuplicateDescriptor(subtype::ETHERNET));
                }
                h.ether = Some(EtherDesc {
                    mac_string: b(3),
                    statistics: u32::from_le_bytes([b(4), b(5), b(6), b(7)]),
                    max_segment_size: w(8),
                    mc_filters: w(10),
                    power_filters: b(12),
                });
                true
            }
            subtype::CALL_MANAGEMENT if elength >= 5 => true,
            subtype::DMM if elength >= 7 => true,
            subtype::MDLM if elength >= 21 => {
                if *mdlm {
                    return Err(DuplicateDescriptor(subtype::MDLM));
                }
                *mdlm = true;
                true
            }
            subtype::MDLM_DETAIL if elength >= 4 => {
                if *detail {
                    return Err(DuplicateDescriptor(subtype::MDLM_DETAIL));
                }
                *detail = true;
                true
            }
            subtype::NCM if elength >= NcmDesc::SIZE => {
                h.ncm = Some(NcmDesc {
                    bcd_ncm: w(3),
                    capabilities: b(5),
                });
                true
            }
            subtype::MBIM if elength >= 12 => {
                h.mbim = true;
                true
            }
            subtype::MBIM_EXTENDED if elength >= 8 => true,
            // CDC_PHONET_MAGIC_NUMBER
            0xab => true,
            _ => false,
        };
        if recognised {
            h.count = h.count.saturating_add(1);
        }
        Ok(())
    }
}

/// `struct usb_cdc_notification`: the 8-byte header of every message on
/// the notification endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Notification {
    /// bmRequestType (0xA1).
    pub request_type: u8,
    /// bNotificationType ([`notify`]).
    pub kind: u8,
    /// wValue.
    pub value: u16,
    /// wIndex: the interface.
    pub index: u16,
    /// wLength: payload bytes after the header.
    pub length: u16,
}

impl Notification {
    /// Header size.
    pub const SIZE: usize = 8;
    /// `bmRequestType` of a class notification to an interface.
    pub const REQUEST_TYPE: u8 = DIR_IN | TYPE_CLASS | RECIP_INTERFACE;

    /// Decode; `None` when fewer than 8 bytes (`cdc_ncm_status` ignores those).
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < Self::SIZE {
            return None;
        }
        Some(Self {
            request_type: b[0],
            kind: b[1],
            value: u16::from_le_bytes([b[2], b[3]]),
            index: u16::from_le_bytes([b[4], b[5]]),
            length: u16::from_le_bytes([b[6], b[7]]),
        })
    }

    /// Encode (a device's job).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let v = self.value.to_le_bytes();
        let i = self.index.to_le_bytes();
        let l = self.length.to_le_bytes();
        [
            self.request_type,
            self.kind,
            v[0],
            v[1],
            i[0],
            i[1],
            l[0],
            l[1],
        ]
    }
}

/// `struct usb_cdc_speed_change`: the CONNECTION_SPEED_CHANGE payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct SpeedChange {
    /// DLBitRRate: downlink (IN pipe) bits per second.
    pub downlink: u32,
    /// ULBitRate: uplink (OUT pipe) bits per second.
    pub uplink: u32,
}

impl SpeedChange {
    /// Payload size.
    pub const SIZE: usize = 8;
    /// Decode the first 8 bytes; `None` if shorter.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < Self::SIZE {
            return None;
        }
        Some(Self {
            downlink: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            uplink: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        })
    }
    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; 8];
        b[..4].copy_from_slice(&self.downlink.to_le_bytes());
        b[4..].copy_from_slice(&self.uplink.to_le_bytes());
        b
    }
}

/// Linux `hex2bin(addr, buf, 6)` over the `iMACAddress` string: exactly
/// 12 hex digits (either case) to 6 bytes; `None` on anything else.
#[must_use]
pub fn parse_mac(text: &[u8]) -> Option<[u8; 6]> {
    const fn nibble(c: u8) -> Option<u8> {
        match c {
            b'0'..=b'9' => Some(c - b'0'),
            b'a'..=b'f' => Some(c - b'a' + 10),
            b'A'..=b'F' => Some(c - b'A' + 10),
            _ => None,
        }
    }
    if text.len() != 12 {
        return None;
    }
    let mut mac = [0u8; 6];
    let mut i = 0;
    while i < 6 {
        mac[i] = (nibble(text[2 * i])? << 4) | nibble(text[2 * i + 1])?;
        i += 1;
    }
    Some(mac)
}

/// A class request to interface `intf` with no data stage or an OUT one.
#[inline]
#[must_use]
pub const fn class_out(request: u8, value: u16, intf: u8, length: u16) -> SetupPacket {
    SetupPacket::new(
        DIR_OUT | TYPE_CLASS | RECIP_INTERFACE,
        request,
        value,
        intf as u16,
        length,
    )
}

/// A class request to interface `intf` with an IN data stage.
#[inline]
#[must_use]
pub const fn class_in(request: u8, value: u16, intf: u8, length: u16) -> SetupPacket {
    SetupPacket::new(
        DIR_IN | TYPE_CLASS | RECIP_INTERFACE,
        request,
        value,
        intf as u16,
        length,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn ncm_blob() -> Vec<u8> {
        let mut v = std::vec![5, 0x24, 0, 0x10, 0x01]; // header
        v.extend_from_slice(&[5, 0x24, 6, 0, 1]); // union 0 -> 1
        v.extend_from_slice(
            &EtherDesc {
                mac_string: 4,
                statistics: 0,
                max_segment_size: 1514,
                mc_filters: 0,
                power_filters: 0,
            }
            .to_bytes(),
        );
        v.extend_from_slice(&[6, 0x24, 0x1a, 0x00, 0x01, 0x3f]); // NCM
        v
    }

    #[test]
    fn parses_an_ncm_function() {
        let v = ncm_blob();
        let h = parse_cdc_header(&v[..], 0..v.len()).unwrap();
        assert_eq!(h.header, Some(HeaderDesc { bcd_cdc: 0x0110 }));
        assert_eq!(
            h.union_desc,
            Some(UnionDesc {
                master: 0,
                slave: 1
            })
        );
        assert_eq!(h.ether.unwrap().max_segment_size, 1514);
        assert_eq!(h.ncm.unwrap().capabilities, 0x3f);
        assert_eq!(h.count, 4);
        assert!(!h.truncated);
    }

    #[test]
    #[allow(clippy::many_single_char_names)]
    fn garbage_duplicates_and_truncation() {
        let mut v = std::vec![0u8]; // garbage byte
        v.extend_from_slice(&[4, 0x05, 0, 0]); // not CS_INTERFACE: skipped
        v.extend(ncm_blob());
        v.extend_from_slice(&[5, 0x24, 6, 2, 3]); // second union: ignored
        let h = parse_cdc_header(&v[..], 0..v.len()).unwrap();
        assert_eq!(h.garbage, 2);
        assert_eq!(
            h.union_desc,
            Some(UnionDesc {
                master: 0,
                slave: 1
            })
        );
        // A second header is fatal.
        let mut d = ncm_blob();
        d.extend_from_slice(&[5, 0x24, 0, 0x10, 0x01]);
        assert_eq!(
            parse_cdc_header(&d[..], 0..d.len()),
            Err(DuplicateDescriptor(subtype::HEADER))
        );
        // A descriptor longer than what is left stops the walk.
        let mut t = ncm_blob();
        t.extend_from_slice(&[9, 0x24, 0x1a]);
        let h = parse_cdc_header(&t[..], 0..t.len()).unwrap();
        assert!(h.truncated);
        assert_eq!(h.count, 4);
        // A wrong-length Ethernet descriptor is not taken.
        let e = [12u8, 0x24, 0x0f, 4, 0, 0, 0, 0, 0xea, 5, 0, 0];
        assert_eq!(parse_cdc_header(&e[..], 0..e.len()).unwrap().ether, None);
    }

    #[test]
    fn mac_strings() {
        assert_eq!(
            parse_mac(b"0200DeadBeef"),
            Some([0x02, 0x00, 0xde, 0xad, 0xbe, 0xef])
        );
        assert_eq!(parse_mac(b"0200DeadBee"), None);
        assert_eq!(parse_mac(b"0200DeadBeeg"), None);
    }

    #[test]
    fn notifications() {
        let n = Notification {
            request_type: 0xa1,
            kind: notify::NETWORK_CONNECTION,
            value: 1,
            index: 0,
            length: 0,
        };
        assert_eq!(Notification::parse(&n.to_bytes()), Some(n));
        assert_eq!(Notification::parse(&n.to_bytes()[..7]), None);
        let s = SpeedChange {
            downlink: 1_000_000_000,
            uplink: 100_000_000,
        };
        assert_eq!(SpeedChange::parse(&s.to_bytes()), Some(s));
        assert_eq!(Notification::REQUEST_TYPE, 0xa1);
    }

    /// The walk `parse_cdc_header` had before it moved onto
    /// `usb::DescriptorHeaders`, transcribed from `cdc_parse_cdc_header`'s
    /// loop: (offsets of the CS_INTERFACE descriptors seen, garbage,
    /// truncated).
    fn linux_walk(src: &[u8], range: Range<usize>) -> (Vec<usize>, u16, bool) {
        let end = range.end.min(src.len());
        let (mut at, mut seen, mut garbage, mut truncated) = (range.start, Vec::new(), 0u16, false);
        while at < end {
            let elength = usize::from(src[at]);
            if elength == 0 {
                garbage += 1;
                at += 1;
                continue;
            }
            if end - at < elength || elength < 3 {
                truncated = true;
                break;
            }
            if src[at + 1] == descriptor::CS_INTERFACE {
                seen.push(at);
            } else {
                garbage += 1;
            }
            at += elength;
        }
        (seen, garbage, truncated)
    }

    proptest! {
        #[test]
        fn cdc_header_total(bytes in proptest::collection::vec(any::<u8>(), 0..96), a in 0usize..100, b in 0usize..100) {
            let _ = parse_cdc_header(&bytes[..], a.min(b)..a.max(b));
        }

        /// Same garbage and truncation as Linux's loop, on blobs made of
        /// short CS_INTERFACE descriptors of unrecognised subtypes (so
        /// nothing ends the walk early with a duplicate), zero bytes and
        /// other descriptor types.
        #[test]
        fn cdc_header_walk_matches_linux(parts in proptest::collection::vec((0u8..6, 0u8..3), 0..24), a in 0usize..80, b in 0usize..80) {
            let mut v = Vec::new();
            for (len, kind) in parts {
                if len == 0 { v.push(0); continue; }
                v.push(len);
                if len > 1 { v.push(if kind == 0 { 0x05 } else { descriptor::CS_INTERFACE }); }
                v.extend(core::iter::repeat_n(0x7f, usize::from(len.saturating_sub(2))));
            }
            let r = a.min(b)..a.max(b);
            let (_, garbage, truncated) = linux_walk(&v, r.clone());
            let h = parse_cdc_header(&v[..], r).unwrap();
            prop_assert_eq!(h.garbage, garbage);
            prop_assert_eq!(h.truncated, truncated);
            prop_assert_eq!(h.count, 0);
        }

        #[test]
        fn mac_model(text in proptest::collection::vec(any::<u8>(), 0..14)) {
            let want = if text.len() == 12 && text.iter().all(u8::is_ascii_hexdigit) {
                let s = core::str::from_utf8(&text).unwrap();
                let mut m = [0u8; 6];
                for i in 0..6 { m[i] = u8::from_str_radix(&s[2*i..2*i+2], 16).unwrap(); }
                Some(m)
            } else { None };
            prop_assert_eq!(parse_mac(&text), want);
        }

        #[test]
        fn notification_roundtrip(rt: u8, k: u8, v: u16, i: u16, l: u16, extra in proptest::collection::vec(any::<u8>(), 0..8)) {
            let n = Notification { request_type: rt, kind: k, value: v, index: i, length: l };
            let mut b = n.to_bytes().to_vec();
            b.extend(extra);
            prop_assert_eq!(Notification::parse(&b), Some(n));
        }
    }
}
