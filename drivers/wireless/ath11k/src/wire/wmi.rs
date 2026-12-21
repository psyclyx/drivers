//! WMI framing (`wmi.h`/`wmi.c`, the same in ath12k): the 4-byte command
//! header (`struct wmi_cmd_hdr`, `WMI_CMD_HDR_CMD_ID`) in front of every
//! command and event, and the TLVs (`struct wmi_tlv`: tag 31..16, length
//! 15..0) that make up its body. Message *content* is the MAC layer's;
//! this module frames, walks and validates, and decodes the two events
//! bring-up waits for (`WMI_SERVICE_READY_EVENTID`, `WMI_READY_EVENTID`).

use qca_fw::wmi as common;

/// `sizeof(struct wmi_cmd_hdr)`.
pub const CMD_HDR_LEN: usize = common::CMD_HDR_LEN;
/// `TLV_HDR_SIZE`.
pub const TLV_HDR_LEN: usize = common::TLV_HDR_LEN;
/// `WMI_CMD_HDR_CMD_ID` (`GENMASK(23, 0)`).
pub const CMD_ID_MASK: u32 = common::CMD_ID_MASK;

/// Command and event ids bring-up uses (`enum wmi_tlv_cmd_id`,
/// `enum wmi_tlv_event_id`; group `g` starts at `(g << 12) | 1`).
pub mod id {
    /// `WMI_INIT_CMDID`.
    pub const INIT_CMD: u32 = 0x1;
    /// `WMI_SERVICE_READY_EVENTID`.
    pub const SERVICE_READY_EVENT: u32 = 0x1;
    /// `WMI_READY_EVENTID`.
    pub const READY_EVENT: u32 = 0x2;
    /// `WMI_SERVICE_AVAILABLE_EVENTID`.
    pub const SERVICE_AVAILABLE_EVENT: u32 = 0x3;
    /// `WMI_SERVICE_READY_EXT_EVENTID` (`WMI_GRP_PDEV`, ninth event).
    pub const SERVICE_READY_EXT_EVENT: u32 = 0x4009;
    /// The first id of group `g` (`WMI_TLV_CMD(grp_id)`).
    #[must_use]
    pub const fn group_start(g: u32) -> u32 {
        (g << 12) | 1
    }
}

/// TLV tags (`enum wmi_tlv_tag`).
pub mod tag {
    /// `WMI_TAG_ARRAY_UINT32`.
    pub const ARRAY_UINT32: u16 = 16;
    /// `WMI_TAG_ARRAY_BYTE`.
    pub const ARRAY_BYTE: u16 = 17;
    /// `WMI_TAG_ARRAY_STRUCT`.
    pub const ARRAY_STRUCT: u16 = 18;
    /// `WMI_TAG_ARRAY_FIXED_STRUCT`.
    pub const ARRAY_FIXED_STRUCT: u16 = 19;
    /// `WMI_TAG_SERVICE_READY_EVENT`.
    pub const SERVICE_READY_EVENT: u16 = 32;
    /// `WMI_TAG_HAL_REG_CAPABILITIES`.
    pub const HAL_REG_CAPABILITIES: u16 = 33;
    /// `WMI_TAG_WLAN_HOST_MEM_REQ`.
    pub const WLAN_HOST_MEM_REQ: u16 = 34;
    /// `WMI_TAG_READY_EVENT`.
    pub const READY_EVENT: u16 = 35;
}

/// Why a WMI message did not parse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WmiError {
    /// Shorter than the command header.
    NoHeader(usize),
    /// A TLV header cut short ("wmi tlv parse failure at byte").
    ShortTlv {
        /// Byte offset of the TLV in the body.
        at: usize,
    },
    /// A TLV longer than what is left.
    TlvOverrun {
        /// Tag.
        tag: u16,
        /// Byte offset.
        at: usize,
        /// Claimed length.
        len: u16,
    },
    /// A TLV shorter than its tag's fixed structure (`wmi_tlv_policies`).
    TlvTooShort {
        /// Tag.
        tag: u16,
        /// Length present.
        len: u16,
        /// Minimum.
        min: u16,
    },
    /// A required TLV is missing.
    Missing(u16),
    /// The output buffer is too small.
    NoRoom {
        /// Bytes needed.
        need: usize,
        /// Bytes available.
        have: usize,
    },
}

impl core::fmt::Display for WmiError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::NoHeader(n) => write!(f, "wmi message of {n} bytes has no header"),
            Self::ShortTlv { at } => write!(f, "wmi tlv header cut short at byte {at}"),
            Self::TlvOverrun { tag, at, len } => {
                write!(f, "wmi tlv {tag} at byte {at} overruns ({len} bytes)")
            }
            Self::TlvTooShort { tag, len, min } => {
                write!(f, "wmi tlv {tag}: {len} bytes, need {min}")
            }
            Self::Missing(t) => write!(f, "wmi tlv {t} missing"),
            Self::NoRoom { need, have } => {
                write!(f, "wmi message needs {need} bytes, buffer has {have}")
            }
        }
    }
}

/// The minimum length of a tag's structure (`wmi_tlv_policies`, the
/// entries bring-up needs).
#[must_use]
pub const fn min_len(tag: u16) -> u16 {
    match tag {
        tag::SERVICE_READY_EVENT => SERVICE_READY_EVENT_LEN as u16,
        tag::READY_EVENT => ReadyEvent::MIN_LEN as u16,
        _ => 0,
    }
}

/// `sizeof(struct wmi_service_ready_event)`: 32 words.
pub const SERVICE_READY_EVENT_LEN: usize = 128;

const fn error(e: common::WmiError) -> WmiError {
    use common::WmiError as E;
    match e {
        E::NoHeader(n) => WmiError::NoHeader(n),
        E::ShortTlv { at } => WmiError::ShortTlv { at },
        E::TlvOverrun { tag, at, len } => WmiError::TlvOverrun { tag, at, len },
        E::TooLong(n) => WmiError::NoRoom {
            need: n,
            have: u16::MAX as usize - 3,
        },
        E::Missing(tag) => WmiError::Missing(tag),
        E::NoRoom { need, have } => WmiError::NoRoom { need, have },
    }
}
/// Split a received message into its id and body.
pub const fn split(msg: &[u8]) -> Result<(u32, &[u8]), WmiError> {
    match common::split(msg) {
        Ok(v) => Ok(v),
        Err(e) => Err(error(e)),
    }
}

/// The command header for `id`.
#[must_use]
pub const fn cmd_header(id: u32) -> [u8; CMD_HDR_LEN] {
    common::cmd_header(id)
}

/// A TLV header for `tag` with `len` value bytes.
#[must_use]
pub const fn tlv_header(tag: u16, len: u16) -> [u8; TLV_HDR_LEN] {
    common::tlv_header(tag, len)
}

/// One TLV.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    /// Tag.
    pub tag: u16,
    /// Value bytes.
    pub value: &'a [u8],
}

/// `ath11k_wmi_tlv_iter()` as an iterator: each item is a TLV or the
/// error that ends the walk.
#[derive(Debug, Clone)]
pub struct Tlvs<'a> {
    values: common::Tlvs<'a>,
    failed: bool,
}

impl<'a> Tlvs<'a> {
    /// Walk `body`.
    #[must_use]
    pub const fn new(body: &'a [u8]) -> Self {
        Self {
            values: common::Tlvs::new(body),
            failed: false,
        }
    }

    /// The first TLV with `tag`, or the first walk error.
    pub fn find(body: &'a [u8], tag: u16) -> Result<&'a [u8], WmiError> {
        for t in Self::new(body) {
            let t = t?;
            if t.tag == tag {
                return Ok(t.value);
            }
        }
        Err(WmiError::Missing(tag))
    }
}

impl<'a> Iterator for Tlvs<'a> {
    type Item = Result<Tlv<'a>, WmiError>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.failed {
            return None;
        }
        let t = match self.values.next()? {
            Ok(t) => t,
            Err(e) => return Some(Err(error(e))),
        };
        let min = min_len(t.tag);
        if t.value.len() < usize::from(min) {
            self.failed = true;
            return Some(Err(WmiError::TlvTooShort {
                tag: t.tag,
                len: t.value.len() as u16,
                min,
            }));
        }
        Some(Ok(Tlv {
            tag: t.tag,
            value: t.value,
        }))
    }
}

/// Lay out a command: header, then `tlvs` (tag, value) in order, into
/// `out`. Returns the length. Values are padded to four bytes as WMI
/// requires (`roundup(len, 4)`).
pub fn build(out: &mut [u8], id: u32, tlvs: &[(u16, &[u8])]) -> Result<usize, WmiError> {
    common::build(out, id, tlvs).map_err(error)
}

/// `struct wmi_ready_event_min` (the fields bring-up reads).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadyEvent {
    /// `fw_abi_vers.abi_version_0`.
    pub abi_version: u32,
    /// `mac_addr`.
    pub mac_addr: [u8; 6],
    /// `status` (0: ready).
    pub status: u32,
    /// `num_total_peers`.
    pub num_total_peers: u32,
    /// `num_extra_peers`.
    pub num_extra_peers: u32,
}

impl ReadyEvent {
    /// `sizeof(struct wmi_ready_event_min)`: abi (24) + mac (8) + 5 words.
    pub const MIN_LEN: usize = 52;

    /// Decode from a `WMI_READY_EVENTID` body (`ath11k_ready_event()`).
    pub fn decode(body: &[u8]) -> Result<Self, WmiError> {
        let v = Tlvs::find(body, tag::READY_EVENT)?;
        let w = |i: usize| u32::from_le_bytes([v[i], v[i + 1], v[i + 2], v[i + 3]]);
        let mut mac = [0; 6];
        mac.copy_from_slice(&v[24..30]);
        Ok(Self {
            abi_version: w(0),
            mac_addr: mac,
            status: w(32),
            num_total_peers: w(44),
            num_extra_peers: w(48),
        })
    }

    /// The TLV value (target side, for models).
    #[must_use]
    pub fn encode(&self) -> [u8; Self::MIN_LEN] {
        let mut v = [0; Self::MIN_LEN];
        v[0..4].copy_from_slice(&self.abi_version.to_le_bytes());
        v[24..30].copy_from_slice(&self.mac_addr);
        v[32..36].copy_from_slice(&self.status.to_le_bytes());
        v[44..48].copy_from_slice(&self.num_total_peers.to_le_bytes());
        v[48..52].copy_from_slice(&self.num_extra_peers.to_le_bytes());
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    #[test]
    fn build_and_walk() {
        let mut out = [0u8; 64];
        let n = build(
            &mut out,
            id::INIT_CMD,
            &[(1, &[1, 2, 3]), (tag::ARRAY_UINT32, &[])],
        )
        .unwrap();
        assert_eq!(n, 4 + 4 + 4 + 4);
        let (cmd, body) = split(&out[..n]).unwrap();
        assert_eq!(cmd, id::INIT_CMD);
        let t: Vec<_> = Tlvs::new(body).collect::<Result<_, _>>().unwrap();
        assert_eq!(
            t[0],
            Tlv {
                tag: 1,
                value: &[1, 2, 3, 0]
            }
        );
        assert_eq!(t[1].tag, tag::ARRAY_UINT32);
    }

    #[test]
    fn policy_minimum_survives_framing() {
        let mut out = [0; 80];
        let n = build(&mut out, id::READY_EVENT, &[(tag::READY_EVENT, &[0; 36])]).unwrap();
        let (_, body) = split(&out[..n]).unwrap();
        let mut tlvs = Tlvs::new(body);
        assert_eq!(
            tlvs.next(),
            Some(Err(WmiError::TlvTooShort {
                tag: tag::READY_EVENT,
                len: 36,
                min: 52
            }))
        );
        assert_eq!(tlvs.next(), None);
        let data = vec![0u8; 65_533];
        assert_eq!(
            build(&mut out, id::INIT_CMD, &[(17, &data)]),
            Err(WmiError::NoRoom {
                need: 65_533,
                have: 65_532
            })
        );
    }

    #[test]
    fn ready_round_trip() {
        let r = ReadyEvent {
            abi_version: 1,
            mac_addr: [2, 3, 4, 5, 6, 7],
            status: 0,
            num_total_peers: 33,
            num_extra_peers: 1,
        };
        let mut out = [0u8; 64];
        let n = build(
            &mut out,
            id::READY_EVENT,
            &[(tag::READY_EVENT, &r.encode())],
        )
        .unwrap();
        let (_, body) = split(&out[..n]).unwrap();
        assert_eq!(ReadyEvent::decode(body), Ok(r));
        assert_eq!(
            ReadyEvent::decode(&body[..8]),
            Err(WmiError::TlvOverrun {
                tag: tag::READY_EVENT,
                at: 0,
                len: 52
            })
        );
    }

    proptest! {
        #[test]
        fn walk_never_panics_and_covers(b in proptest::collection::vec(any::<u8>(), 0..96)) {
            let mut covered = 0;
            for t in Tlvs::new(&b) {
                match t {
                    Ok(t) => covered += TLV_HDR_LEN + t.value.len(),
                    Err(_) => break,
                }
            }
            prop_assert!(covered <= b.len());
        }
        #[test]
        fn build_walk_round_trip(vals in proptest::collection::vec((100u16..200, proptest::collection::vec(any::<u8>(), 0..20)), 0..6)) {
            let tlvs: Vec<(u16, &[u8])> = vals.iter().map(|(t, v)| (*t, v.as_slice())).collect();
            let mut out = [0u8; 256];
            let n = build(&mut out, 0x5001, &tlvs).unwrap();
            let (id, body) = split(&out[..n]).unwrap();
            prop_assert_eq!(id, 0x5001);
            let got: Vec<_> = Tlvs::new(body).collect::<Result<_, _>>().unwrap();
            prop_assert_eq!(got.len(), vals.len());
            for (g, (t, v)) in got.iter().zip(&vals) {
                prop_assert_eq!(g.tag, *t);
                prop_assert_eq!(&g.value[..v.len()], v.as_slice());
            }
        }
    }
}
