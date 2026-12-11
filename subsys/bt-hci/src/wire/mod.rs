//! On-the-wire HCI: the packet indicators, the command / event / ACL /
//! SCO / ISO headers, command parameter blocks, event and return
//! parameter decoders, and the feature and supported-command bit maps
//! (Bluetooth Core 5.4 Vol 4 Part E §5.4 and §7; Linux
//! `include/net/bluetooth/hci.h`).
//!
//! Everything here is a pure function over bytes: no state, no I/O, total
//! on any input (a decoder returns `None` or an error rather than
//! panicking). A reader of an HCI capture (btmon, an H:4 log) can use this
//! module without the rest of the crate.

pub mod addr;
pub mod cmd;
pub mod data;
pub mod event;
pub mod features;
pub mod opcode;
pub mod rp;

pub use addr::BdAddr;
pub use cmd::{CommandHeader, EncodeError, encode_command};
pub use data::{AclHeader, IsoHeader, ScoHeader};
pub use event::{Event, EventHeader, LeEvent};
pub use features::{Commands, Features, LeFeatures};
pub use opcode::Opcode;

/// `HCI_COMMAND_HDR_SIZE`: opcode (2) + parameter length (1).
pub const COMMAND_HDR_SIZE: usize = 3;
/// `HCI_EVENT_HDR_SIZE`: event code (1) + parameter length (1).
pub const EVENT_HDR_SIZE: usize = 2;
/// `HCI_ACL_HDR_SIZE`: handle and flags (2) + data length (2).
pub const ACL_HDR_SIZE: usize = 4;
/// `HCI_SCO_HDR_SIZE`: handle and flags (2) + data length (1).
pub const SCO_HDR_SIZE: usize = 3;
/// `HCI_ISO_HDR_SIZE`: handle and flags (2) + data length (2).
pub const ISO_HDR_SIZE: usize = 4;
/// `HCI_MAX_EVENT_SIZE`: the largest event packet, header included.
pub const MAX_EVENT_SIZE: usize = 260;
/// `HCI_MAX_EVENT_PLEN`.
pub const MAX_EVENT_PLEN: usize = 255;
/// Largest command parameter block (one length byte).
pub const MAX_COMMAND_PLEN: usize = 255;
/// `HCI_MAX_ACL_SIZE`: the largest ACL payload Linux accepts.
pub const MAX_ACL_SIZE: usize = 1024;
/// `HCI_MAX_SCO_SIZE`.
pub const MAX_SCO_SIZE: usize = 255;
/// `HCI_MAX_ISO_SIZE`.
pub const MAX_ISO_SIZE: usize = 251;
/// `HCI_MAX_FRAME_SIZE`: `HCI_MAX_ACL_SIZE + 4`.
pub const MAX_FRAME_SIZE: usize = MAX_ACL_SIZE + 4;
/// `HCI_MIN_LE_MTU`: the smallest LE ACL MTU a controller may report.
pub const MIN_LE_MTU: u16 = 0x001b;
/// `HCI_MAX_NAME_LENGTH`.
pub const MAX_NAME_LENGTH: usize = 248;

/// The H:4 packet indicator (`HCI_COMMAND_PKT` ..), also the type tag a
/// transport carries beside each packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum PacketType {
    /// `HCI_COMMAND_PKT`.
    Command = 0x01,
    /// `HCI_ACLDATA_PKT`.
    Acl = 0x02,
    /// `HCI_SCODATA_PKT`.
    Sco = 0x03,
    /// `HCI_EVENT_PKT`.
    Event = 0x04,
    /// `HCI_ISODATA_PKT`.
    Iso = 0x05,
}

impl PacketType {
    /// Decode an H:4 indicator.
    #[inline]
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0x01 => Self::Command,
            0x02 => Self::Acl,
            0x03 => Self::Sco,
            0x04 => Self::Event,
            0x05 => Self::Iso,
            _ => return None,
        })
    }

    /// Bytes of this packet type's header.
    #[inline]
    #[must_use]
    pub const fn header_len(self) -> usize {
        match self {
            Self::Command | Self::Sco => 3,
            Self::Event => 2,
            Self::Acl | Self::Iso => 4,
        }
    }

    /// The payload length a complete header announces (`hci_event_hdr
    /// ->plen`, `hci_acl_dlen`, `hci_sco_hdr->dlen`, `hci_iso_data_len`).
    /// `hdr` must hold at least [`header_len`](Self::header_len) bytes;
    /// `None` otherwise.
    #[inline]
    #[must_use]
    pub fn payload_len(self, hdr: &[u8]) -> Option<usize> {
        if hdr.len() < self.header_len() {
            return None;
        }
        Some(match self {
            Self::Command | Self::Sco => usize::from(hdr[2]),
            Self::Event => usize::from(hdr[1]),
            Self::Acl => usize::from(u16::from_le_bytes([hdr[2], hdr[3]])),
            // The ISO data length is 14 bits (Vol 4 Part E §5.4.5).
            Self::Iso => usize::from(u16::from_le_bytes([hdr[2], hdr[3]]) & 0x3fff),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn indicators_match_linux() {
        for (v, t) in [
            (1, PacketType::Command),
            (2, PacketType::Acl),
            (3, PacketType::Sco),
            (4, PacketType::Event),
            (5, PacketType::Iso),
        ] {
            assert_eq!(PacketType::from_u8(v), Some(t));
            assert_eq!(t as u8, v);
        }
        assert_eq!(PacketType::from_u8(0), None);
        assert_eq!(PacketType::from_u8(6), None);
        assert_eq!(MAX_FRAME_SIZE, 1028);
    }

    proptest! {
        #[test]
        fn payload_len_total(t in 1u8..=5, hdr in proptest::collection::vec(any::<u8>(), 0..6)) {
            let t = PacketType::from_u8(t).unwrap();
            let r = t.payload_len(&hdr);
            prop_assert_eq!(r.is_some(), hdr.len() >= t.header_len());
            if let Some(n) = r {
                let max = match t { PacketType::Acl => 0xffff, PacketType::Iso => 0x3fff, _ => 0xff };
                prop_assert!(n <= max);
            }
        }
    }
}
