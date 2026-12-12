//! Host-to-card commands and card-to-host events (Linux `fw.h`, `fw.c`,
//! `efuse.h`, `main.c` `rtw_dump_hw_feature()`).
//!
//! The firmware listens on two channels:
//!
//! * an **H2C command**: 8 bytes, the first byte its id
//!   (`SET_H2C_CMD_ID_CLASS`), written to one of four register mailboxes
//!   (`REG_HMEBOX0..3` + `_EX`) in turn;
//! * an **H2C packet**: [`H2C_PKT_SIZE`] bytes with an 8-byte header
//!   (category 1, command `0xff`, a sub-command, total length, sequence
//!   number) sent through the H2C TX queue (3081 parts only).
//!
//! It answers with **C2H events**: RX packets whose descriptor has `C2H`
//! set, starting with an id and a sequence byte ([`C2h`]), or for the
//! hardware feature report, bytes in `REG_C2HEVT` ([`HwCap`]).

use super::{bits, le32, put};

/// `H2C_PKT_SIZE`.
pub const H2C_PKT_SIZE: usize = 32;
/// `H2C_PKT_HDR_SIZE`.
pub const H2C_PKT_HDR_SIZE: usize = 8;
/// An H2C mailbox command's size (`struct rtw_h2c_cmd`).
pub const H2C_CMD_SIZE: usize = 8;
/// `H2C_PKT_CATEGORY`.
pub const H2C_PKT_CATEGORY: u8 = 0x01;
/// `H2C_PKT_CMD_ID`.
pub const H2C_PKT_CMD_ID: u8 = 0xff;
/// The mailboxes (`REG_HMEBOX0..3`).
pub const H2C_BOXES: u8 = 4;

/// H2C packet sub-commands (`H2C_PKT_*`).
pub mod pkt {
    /// `H2C_PKT_CH_SWITCH`.
    pub const CH_SWITCH: u16 = 0x02;
    /// `H2C_PKT_UPDATE_PKT`.
    pub const UPDATE_PKT: u16 = 0x0c;
    /// `H2C_PKT_GENERAL_INFO`.
    pub const GENERAL_INFO: u16 = 0x0d;
    /// `H2C_PKT_IQK`.
    pub const IQK: u16 = 0x0e;
    /// `H2C_PKT_PHYDM_INFO`.
    pub const PHYDM_INFO: u16 = 0x11;
    /// `H2C_PKT_SCAN_OFFLOAD`.
    pub const SCAN_OFFLOAD: u16 = 0x19;
}

/// H2C command ids the transport sends (`H2C_CMD_*`).
pub mod cmd {
    /// `H2C_CMD_QUERY_BT_INFO`.
    pub const QUERY_BT_INFO: u8 = 0x61;
    /// `H2C_CMD_QUERY_BT_MP_INFO`: answered by `C2H_BT_MP_INFO`.
    pub const QUERY_BT_MP_INFO: u8 = 0x67;
    /// `H2C_CMD_RECOVER_BT_DEV`.
    pub const RECOVER_BT_DEV: u8 = 0xd1;
}

/// C2H event ids (`enum rtw_c2h_cmd_id`).
pub mod c2h {
    /// `C2H_CCX_TX_RPT`.
    pub const CCX_TX_RPT: u8 = 0x03;
    /// `C2H_BT_INFO`.
    pub const BT_INFO: u8 = 0x09;
    /// `C2H_BT_MP_INFO`.
    pub const BT_MP_INFO: u8 = 0x0b;
    /// `C2H_RA_RPT`.
    pub const RA_RPT: u8 = 0x0c;
    /// `C2H_HW_FEATURE_REPORT`.
    pub const HW_FEATURE_REPORT: u8 = 0x19;
    /// `C2H_WLAN_INFO`.
    pub const WLAN_INFO: u8 = 0x27;
    /// `C2H_WLAN_RFON`: the firmware left LPS.
    pub const WLAN_RFON: u8 = 0x32;
    /// `C2H_BCN_FILTER_NOTIFY`.
    pub const BCN_FILTER_NOTIFY: u8 = 0x36;
    /// `C2H_ADAPTIVITY`.
    pub const ADAPTIVITY: u8 = 0x37;
    /// `C2H_SCAN_RESULT`.
    pub const SCAN_RESULT: u8 = 0x38;
    /// `C2H_HW_FEATURE_DUMP`: what the host writes to `REG_C2HEVT` to ask for the report.
    pub const HW_FEATURE_DUMP: u8 = 0xfd;
    /// `C2H_HALMAC`: a sub-command in the first payload byte.
    pub const HALMAC: u8 = 0xff;
}

/// An H2C mailbox command: id and up to seven payload bytes.
#[must_use]
pub fn command(id: u8, payload: &[u8]) -> Option<[u8; H2C_CMD_SIZE]> {
    if payload.len() > H2C_CMD_SIZE - 1 {
        return None;
    }
    let mut c = [0u8; H2C_CMD_SIZE];
    c[0] = id;
    c[1..=payload.len()].copy_from_slice(payload);
    Some(c)
}

/// The two words a mailbox command is written as: `(msg, msg_ext)`; the
/// extension goes first (`rtw_fw_send_h2c_command()`).
#[inline]
#[must_use]
pub const fn command_words(c: &[u8; H2C_CMD_SIZE]) -> (u32, u32) {
    (le32(c, 0), le32(c, 4))
}

/// `rtw_fw_query_bt_mp_info()`: ask the BT firmware something; the answer
/// is a `C2H_BT_MP_INFO` with `seq` in the high nibble of its first payload byte.
#[must_use]
pub const fn query_bt_mp_info(seq: u8, op: u8, p1: u8, p2: u8, p3: u8) -> [u8; H2C_CMD_SIZE] {
    let w0 = put(cmd::QUERY_BT_MP_INFO as u32, 7, 0)
        | put(seq as u32, 15, 12)
        | put(op as u32, 23, 16)
        | put(p1 as u32, 31, 24);
    let w1 = put(p2 as u32, 7, 0) | put(p3 as u32, 15, 8);
    let a = w0.to_le_bytes();
    let b = w1.to_le_bytes();
    [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]]
}

/// `rtw_fw_set_recover_bt_device()` (RTL8821CE after every download).
#[must_use]
pub const fn recover_bt_device() -> [u8; H2C_CMD_SIZE] {
    [cmd::RECOVER_BT_DEV, 1, 0, 0, 0, 0, 0, 0]
}

/// An H2C packet's header fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct H2cPktHdr {
    /// `SET_PKT_H2C_SUB_CMD_ID`.
    pub sub_cmd: u16,
    /// `SET_PKT_H2C_TOTAL_LEN`: header + payload bytes.
    pub total_len: u16,
    /// `FW_OFFLOAD_H2C_SET_SEQ_NUM`.
    pub seq: u16,
}

/// `rtw_h2c_pkt_set_header()` + total length + sequence: a 32-byte packet
/// with `payload` after the header. `None` if it does not fit.
#[must_use]
pub fn packet(sub_cmd: u16, seq: u16, payload: &[u8]) -> Option<[u8; H2C_PKT_SIZE]> {
    if payload.len() > H2C_PKT_SIZE - H2C_PKT_HDR_SIZE {
        return None;
    }
    let mut p = [0u8; H2C_PKT_SIZE];
    let w0 = put(u32::from(H2C_PKT_CATEGORY), 6, 0)
        | put(u32::from(H2C_PKT_CMD_ID), 15, 8)
        | put(u32::from(sub_cmd), 31, 16);
    let w1 = put((H2C_PKT_HDR_SIZE + payload.len()) as u32, 15, 0) | put(u32::from(seq), 31, 16);
    p[0..4].copy_from_slice(&w0.to_le_bytes());
    p[4..8].copy_from_slice(&w1.to_le_bytes());
    p[8..8 + payload.len()].copy_from_slice(payload);
    Some(p)
}

/// Read an H2C packet's header back; `None` unless it is category 1, command `0xff`.
#[must_use]
pub const fn decode_packet(p: &[u8]) -> Option<H2cPktHdr> {
    if p.len() < H2C_PKT_HDR_SIZE {
        return None;
    }
    let w0 = le32(p, 0);
    let w1 = le32(p, 4);
    if bits(w0, 6, 0) != H2C_PKT_CATEGORY as u32 || bits(w0, 15, 8) != H2C_PKT_CMD_ID as u32 {
        return None;
    }
    Some(H2cPktHdr {
        sub_cmd: bits(w0, 31, 16) as u16,
        total_len: bits(w1, 15, 0) as u16,
        seq: bits(w1, 31, 16) as u16,
    })
}

/// `rtw_fw_send_general_info()`'s payload: the firmware TX buffer's page
/// offset from the reserved boundary (`GENERAL_INFO_SET_FW_TX_BOUNDARY`).
#[must_use]
pub const fn general_info(fw_tx_boundary: u8) -> [u8; 4] {
    [0, 0, fw_tx_boundary, 0]
}

/// `rtw_fw_send_phydm_info()`'s payload.
#[must_use]
pub const fn phydm_info(rfe: u8, rf_type: u8, cut: u8, rx_ant: u8, tx_ant: u8) -> [u8; 8] {
    [
        rfe,
        rf_type,
        cut,
        (rx_ant & 0xf) | (tx_ant & 0xf) << 4,
        0,
        0,
        0,
        0,
    ]
}

/// `FW_RF_1T1R` / `FW_RF_2T2R` (`enum rtw_fw_rf_type`).
pub mod fw_rf {
    /// `FW_RF_2T2R`.
    pub const T2R2: u8 = 2;
    /// `FW_RF_1T1R`.
    pub const T1R1: u8 = 4;
}

/// A C2H event (`struct rtw_c2h_cmd`): id, sequence, payload length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct C2h {
    /// `id`.
    pub id: u8,
    /// `seq`.
    pub seq: u8,
    /// Payload bytes after the two header bytes (`skb->len - pkt_offset - 2`).
    pub len: u16,
}

impl C2h {
    /// The event at the start of a C2H packet of `pkt_len` bytes; `None` if shorter than its header.
    #[must_use]
    pub const fn decode(head: [u8; 2], pkt_len: u16) -> Option<Self> {
        if pkt_len < 2 {
            return None;
        }
        Some(Self {
            id: head[0],
            seq: head[1],
            len: pkt_len - 2,
        })
    }
}

/// `HW_FEATURE_LEN`: report bytes after `REG_C2HEVT`'s id and sequence.
pub const HW_FEATURE_LEN: usize = 13;

/// The hardware capabilities the firmware reports after its first boot
/// (`rtw_dump_hw_feature()`, `GET_EFUSE_HW_CAP_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HwCap {
    /// `hw_cap.hci`.
    pub hci: u8,
    /// `hw_cap.bw`: `BIT(RTW_CHANNEL_WIDTH_*)` (20 = bit 0, 40 = bit 1, 80 = bit 2).
    pub bw: u8,
    /// `hw_cap.nss` (0: no limit reported).
    pub nss: u8,
    /// `hw_cap.ptcl`.
    pub ptcl: u8,
    /// `hw_cap.ant_num`.
    pub ant_num: u8,
}

/// `EFUSE_HW_CAP_IGNORE`.
pub const HW_CAP_IGNORE: u8 = 0;

impl HwCap {
    /// Decode the report bytes (`REG_C2HEVT + 2` onwards). `rf_paths` is
    /// `hal.rf_path_num`, which caps `nss` as Linux does.
    #[must_use]
    pub const fn decode(r: &[u8; HW_FEATURE_LEN], rf_paths: u8) -> Self {
        let w1 = le32(r, 4);
        let bw_cap = bits(w1, 18, 16) as u8;
        // linux: hw_bw_cap_to_bitamp()
        let bw = match bw_cap {
            0 | 7 => 0b111,
            6 => 0b011,
            _ => 0b001,
        };
        let mut nss = bits(w1, 20, 19) as u8;
        if nss == HW_CAP_IGNORE || nss > rf_paths {
            nss = rf_paths;
        }
        Self {
            hci: bits(w1, 3, 0) as u8,
            bw,
            nss,
            ptcl: bits(w1, 27, 26) as u8,
            ant_num: bits(w1, 23, 21) as u8,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn packets_round_trip(sub: u16, seq: u16, payload in proptest::collection::vec(any::<u8>(), 0..=24)) {
            let p = packet(sub, seq, &payload).unwrap();
            let h = decode_packet(&p).unwrap();
            prop_assert_eq!(h, H2cPktHdr { sub_cmd: sub, total_len: 8 + payload.len() as u16, seq });
            prop_assert_eq!(&p[8..8 + payload.len()], &payload[..]);
            prop_assert!(p[8 + payload.len()..].iter().all(|&b| b == 0));
        }

        #[test]
        fn commands_carry_their_bytes(id: u8, payload in proptest::collection::vec(any::<u8>(), 0..=7)) {
            let c = command(id, &payload).unwrap();
            prop_assert_eq!(c[0], id);
            let (w0, w1) = command_words(&c);
            let mut back = [0u8; 8];
            back[..4].copy_from_slice(&w0.to_le_bytes());
            back[4..].copy_from_slice(&w1.to_le_bytes());
            prop_assert_eq!(back, c);
        }

        #[test]
        fn hw_cap_nss_is_capped(r: [u8; 13], paths in 1u8..=2) {
            let c = HwCap::decode(&r, paths);
            prop_assert!(c.nss >= 1 && c.nss <= paths);
            prop_assert!(c.bw & 1 == 1);
        }
    }

    #[test]
    fn linux_layouts() {
        assert!(command(1, &[0; 8]).is_none());
        assert!(packet(1, 0, &[0; 25]).is_none());
        let q = query_bt_mp_info(3, 0x10, 0xaa, 0xbb, 0xcc);
        assert_eq!(q, [0x67, 0x30, 0x10, 0xaa, 0xbb, 0xcc, 0, 0]);
        let p = packet(pkt::GENERAL_INFO, 5, &general_info(4)).unwrap();
        assert_eq!(&p[..12], &[0x01, 0xff, 0x0d, 0, 12, 0, 5, 0, 0, 0, 4, 0]);
        let mut r = [0u8; 13];
        r[4..8]
            .copy_from_slice(&((6u32 << 16) | (2 << 19) | (2 << 21) | (3 << 26) | 1).to_le_bytes());
        assert_eq!(
            HwCap::decode(&r, 2),
            HwCap {
                hci: 1,
                bw: 0b011,
                nss: 2,
                ptcl: 3,
                ant_num: 2
            }
        );
        assert_eq!(
            C2h::decode([0x0b, 7], 10),
            Some(C2h {
                id: 0x0b,
                seq: 7,
                len: 8
            })
        );
    }
}
