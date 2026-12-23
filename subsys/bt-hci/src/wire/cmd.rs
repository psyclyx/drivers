//! Command packets (Vol 4 Part E §5.4.1) and the parameter blocks of the
//! commands this crate sends, laid out as Linux's `struct hci_cp_*`.

use super::addr::BdAddr;
use super::opcode::Opcode;
use super::{COMMAND_HDR_SIZE, MAX_COMMAND_PLEN};

/// Why a command did not encode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// More than 255 parameter bytes.
    ParamsTooLong {
        /// Bytes given.
        len: usize,
    },
    /// The output buffer is shorter than header plus parameters.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
}

impl core::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::ParamsTooLong { len } => write!(f, "{len} parameter bytes, at most 255"),
            Self::BufferTooSmall { need, have } => write!(f, "need {need} bytes, have {have}"),
        }
    }
}

/// `struct hci_command_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CommandHeader {
    /// The opcode.
    pub opcode: Opcode,
    /// Parameter bytes that follow.
    pub plen: u8,
}

impl CommandHeader {
    /// Decode the header at `b[0..3]`.
    #[inline]
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        let h = b.get(..COMMAND_HDR_SIZE)?;
        Some(Self {
            opcode: Opcode(u16::from_le_bytes([h[0], h[1]])),
            plen: h[2],
        })
    }

    /// The three header bytes.
    #[inline]
    #[must_use]
    pub const fn to_bytes(self) -> [u8; COMMAND_HDR_SIZE] {
        let o = self.opcode.0.to_le_bytes();
        [o[0], o[1], self.plen]
    }
}

/// Lay out a command packet (header and parameters) in `out`; returns
/// the packet length (`hci_prepare_cmd`).
#[inline]
pub fn encode_command(out: &mut [u8], opcode: Opcode, params: &[u8]) -> Result<usize, EncodeError> {
    if params.len() > MAX_COMMAND_PLEN {
        return Err(EncodeError::ParamsTooLong { len: params.len() });
    }
    let need = COMMAND_HDR_SIZE + params.len();
    if out.len() < need {
        return Err(EncodeError::BufferTooSmall {
            need,
            have: out.len(),
        });
    }
    out[..COMMAND_HDR_SIZE].copy_from_slice(
        &CommandHeader {
            opcode,
            plen: params.len() as u8,
        }
        .to_bytes(),
    );
    out[COMMAND_HDR_SIZE..need].copy_from_slice(params);
    Ok(need)
}

/// The General Inquiry Access Code (`giac` in `hci_inquiry_sync`).
pub const GIAC: [u8; 3] = [0x33, 0x8b, 0x9e];
/// The Limited Inquiry Access Code (`liac`).
pub const LIAC: [u8; 3] = [0x00, 0x8b, 0x9e];

/// `struct hci_cp_inquiry`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Inquiry {
    /// Access code ([`GIAC`] or [`LIAC`]).
    pub lap: [u8; 3],
    /// Duration in units of 1.28 s (1..=0x30).
    pub length: u8,
    /// Responses before the controller stops (0 = unlimited).
    pub num_rsp: u8,
}

impl Inquiry {
    /// The parameter bytes.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 5] {
        [
            self.lap[0],
            self.lap[1],
            self.lap[2],
            self.length,
            self.num_rsp,
        ]
    }
}

/// `struct hci_cp_create_conn`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CreateConn {
    /// Remote address.
    pub bdaddr: BdAddr,
    /// Allowed ACL packet types (`conn->pkt_type`).
    pub pkt_type: u16,
    /// Page scan repetition mode (0x02 without inquiry data).
    pub pscan_rep_mode: u8,
    /// Reserved (page scan mode).
    pub pscan_mode: u8,
    /// Clock offset, bit 15 = valid.
    pub clock_offset: u16,
    /// Allow role switch.
    pub role_switch: u8,
}

impl CreateConn {
    /// The parameter bytes.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 13] {
        let a = self.bdaddr.0;
        let p = self.pkt_type.to_le_bytes();
        let c = self.clock_offset.to_le_bytes();
        [
            a[0],
            a[1],
            a[2],
            a[3],
            a[4],
            a[5],
            p[0],
            p[1],
            self.pscan_rep_mode,
            self.pscan_mode,
            c[0],
            c[1],
            self.role_switch,
        ]
    }
}

/// `struct hci_cp_disconnect`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Disconnect {
    /// Connection handle.
    pub handle: u16,
    /// Reason (`HCI_ERROR_REMOTE_USER_TERM` 0x13 normally).
    pub reason: u8,
}

impl Disconnect {
    /// The parameter bytes.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 3] {
        let h = self.handle.to_le_bytes();
        [h[0], h[1], self.reason]
    }
}

/// `struct hci_cp_le_set_scan_param`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LeScanParam {
    /// `LE_SCAN_PASSIVE` (0) or `LE_SCAN_ACTIVE` (1).
    pub scan_type: u8,
    /// Interval in 0.625 ms units.
    pub interval: u16,
    /// Window in 0.625 ms units.
    pub window: u16,
    /// Own address type.
    pub own_address_type: u8,
    /// Filter policy (0 = accept all).
    pub filter_policy: u8,
}

impl LeScanParam {
    /// The parameter bytes.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 7] {
        let i = self.interval.to_le_bytes();
        let w = self.window.to_le_bytes();
        [
            self.scan_type,
            i[0],
            i[1],
            w[0],
            w[1],
            self.own_address_type,
            self.filter_policy,
        ]
    }

    /// The same scan as `struct hci_cp_le_set_ext_scan_params`, on the
    /// 1M PHY alone.
    #[must_use]
    pub const fn to_ext_bytes(&self) -> [u8; 8] {
        let i = self.interval.to_le_bytes();
        let w = self.window.to_le_bytes();
        [
            self.own_address_type,
            self.filter_policy,
            0x01, // LE_SCAN_PHY_1M
            self.scan_type,
            i[0],
            i[1],
            w[0],
            w[1],
        ]
    }
}

/// `struct hci_cp_le_set_scan_enable`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LeScanEnable {
    /// `LE_SCAN_ENABLE`/`LE_SCAN_DISABLE`.
    pub enable: u8,
    /// `LE_SCAN_FILTER_DUP_ENABLE`/`_DISABLE`.
    pub filter_dup: u8,
}

impl LeScanEnable {
    /// The parameter bytes.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 2] {
        [self.enable, self.filter_dup]
    }

    /// `struct hci_cp_le_set_ext_scan_enable`: until it is disabled.
    #[must_use]
    pub const fn to_ext_bytes(&self) -> [u8; 6] {
        [self.enable, self.filter_dup, 0, 0, 0, 0]
    }
}

/// `struct hci_cp_le_create_conn`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LeCreateConn {
    /// Scan interval while initiating (`le_scan_int_connect`).
    pub scan_interval: u16,
    /// Scan window while initiating (`le_scan_window_connect`).
    pub scan_window: u16,
    /// Initiator filter policy (0 = use the peer address).
    pub filter_policy: u8,
    /// Peer address type (0 public, 1 random).
    pub peer_addr_type: u8,
    /// Peer address.
    pub peer_addr: BdAddr,
    /// Own address type.
    pub own_address_type: u8,
    /// Minimum connection interval (1.25 ms units).
    pub conn_interval_min: u16,
    /// Maximum connection interval.
    pub conn_interval_max: u16,
    /// Peripheral latency.
    pub conn_latency: u16,
    /// Supervision timeout (10 ms units).
    pub supervision_timeout: u16,
    /// Minimum connection event length.
    pub min_ce_len: u16,
    /// Maximum connection event length.
    pub max_ce_len: u16,
}

impl LeCreateConn {
    /// The parameter bytes.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 25] {
        let mut b = [0u8; 25];
        b[0..2].copy_from_slice(&self.scan_interval.to_le_bytes());
        b[2..4].copy_from_slice(&self.scan_window.to_le_bytes());
        b[4] = self.filter_policy;
        b[5] = self.peer_addr_type;
        b[6..12].copy_from_slice(&self.peer_addr.0);
        b[12] = self.own_address_type;
        b[13..15].copy_from_slice(&self.conn_interval_min.to_le_bytes());
        b[15..17].copy_from_slice(&self.conn_interval_max.to_le_bytes());
        b[17..19].copy_from_slice(&self.conn_latency.to_le_bytes());
        b[19..21].copy_from_slice(&self.supervision_timeout.to_le_bytes());
        b[21..23].copy_from_slice(&self.min_ce_len.to_le_bytes());
        b[23..25].copy_from_slice(&self.max_ce_len.to_le_bytes());
        b
    }
}

/// `struct hci_cp_read_stored_link_key` / `hci_cp_delete_stored_link_key`:
/// an address and an "all" flag.
#[must_use]
pub const fn addr_and_flag(bdaddr: BdAddr, all: u8) -> [u8; 7] {
    let a = bdaddr.0;
    [a[0], a[1], a[2], a[3], a[4], a[5], all]
}

/// One little-endian `u16` parameter.
#[must_use]
pub const fn le16(v: u16) -> [u8; 2] {
    v.to_le_bytes()
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn reset_packet() {
        let mut b = [0u8; 8];
        assert_eq!(encode_command(&mut b, Opcode::RESET, &[]), Ok(3));
        assert_eq!(&b[..3], &[0x03, 0x0c, 0x00]);
        let n = encode_command(
            &mut b,
            Opcode::INQUIRY,
            &Inquiry {
                lap: GIAC,
                length: 8,
                num_rsp: 0,
            }
            .to_bytes(),
        )
        .unwrap();
        assert_eq!(&b[..n], &[0x01, 0x04, 5, 0x33, 0x8b, 0x9e, 8, 0]);
        assert_eq!(
            encode_command(&mut b, Opcode::RESET, &[0; 6]),
            Err(EncodeError::BufferTooSmall { need: 9, have: 8 })
        );
        let big = [0u8; 256];
        let mut out = [0u8; 300];
        assert_eq!(
            encode_command(&mut out, Opcode::RESET, &big),
            Err(EncodeError::ParamsTooLong { len: 256 })
        );
    }

    #[test]
    fn le_create_conn_layout() {
        let c = LeCreateConn {
            scan_interval: 0x60,
            scan_window: 0x60,
            filter_policy: 0,
            peer_addr_type: 1,
            peer_addr: BdAddr([1, 2, 3, 4, 5, 6]),
            own_address_type: 0,
            conn_interval_min: 0x18,
            conn_interval_max: 0x28,
            conn_latency: 0,
            supervision_timeout: 0x2a,
            min_ce_len: 0,
            max_ce_len: 0,
        }
        .to_bytes();
        assert_eq!(&c[..6], &[0x60, 0, 0x60, 0, 0, 1]);
        assert_eq!(&c[6..12], &[1, 2, 3, 4, 5, 6]);
        assert_eq!(&c[13..21], &[0x18, 0, 0x28, 0, 0, 0, 0x2a, 0]);
    }

    proptest! {
        #[test]
        fn encode_parse_roundtrip(op in any::<u16>(), params in proptest::collection::vec(any::<u8>(), 0..=255)) {
            let mut b = [0u8; 258];
            let n = encode_command(&mut b, Opcode(op), &params).unwrap();
            prop_assert_eq!(n, 3 + params.len());
            let h = CommandHeader::parse(&b[..n]).unwrap();
            prop_assert_eq!(h.opcode, Opcode(op));
            prop_assert_eq!(usize::from(h.plen), params.len());
            prop_assert_eq!(&b[3..n], &params[..]);
        }
    }
}
