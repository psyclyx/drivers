//! What the host learns about its controller during bring-up (the
//! `struct hci_dev` fields the `hci_cc_*` handlers of `hci_event.c`
//! fill), and [`ControllerInfo::apply`], the pure function from one
//! Command Complete to the updated record, with Linux's fix-ups and
//! validity checks.

use crate::quirks::Quirks;
use crate::wire::features::{Commands, Features, LeFeatures, MAX_PAGES, lmp};
use crate::wire::rp::{
    self, BufferSize, LeBufferSize, LeBufferSizeV2, LeMaxDataLen, LocalExtFeatures, LocalVersion,
    Octets8,
};
use crate::wire::{BdAddr, MAX_NAME_LENGTH, MIN_LE_MTU, Opcode};

/// `HCI_ERROR_UNKNOWN_CMD`.
pub const ERR_UNKNOWN_CMD: u8 = 0x01;
/// `HCI_ERROR_INVALID_PARAMETERS`.
pub const ERR_INVALID_PARAMETERS: u8 = 0x12;
/// `HCI_ERROR_REMOTE_USER_TERM`.
pub const ERR_REMOTE_USER_TERM: u8 = 0x13;
/// `HCI_ERROR_UNSPECIFIED`.
pub const ERR_UNSPECIFIED: u8 = 0x1f;
/// `HCI_TX_POWER_INVALID`.
pub const TX_POWER_INVALID: i8 = 127;

/// `BLUETOOTH_VER_1_1`.
pub const VER_1_1: u8 = 1;
/// `BLUETOOTH_VER_1_2`.
pub const VER_1_2: u8 = 2;
/// `BLUETOOTH_VER_2_0`.
pub const VER_2_0: u8 = 3;
/// `BLUETOOTH_VER_2_1`.
pub const VER_2_1: u8 = 4;
/// `BLUETOOTH_VER_4_0`.
pub const VER_4_0: u8 = 6;

/// ACL packet types (`HCI_DM1` ..).
pub mod pkt {
    /// `HCI_DM1`.
    pub const DM1: u16 = 0x0008;
    /// `HCI_DH1`.
    pub const DH1: u16 = 0x0010;
    /// `HCI_HV1`.
    pub const HV1: u16 = 0x0020;
    /// `HCI_HV2`.
    pub const HV2: u16 = 0x0040;
    /// `HCI_HV3`.
    pub const HV3: u16 = 0x0080;
    /// `HCI_DM3`.
    pub const DM3: u16 = 0x0400;
    /// `HCI_DH3`.
    pub const DH3: u16 = 0x0800;
    /// `HCI_DM5`.
    pub const DM5: u16 = 0x4000;
    /// `HCI_DH5`.
    pub const DH5: u16 = 0x8000;
    /// `SCO_PTYPE_MASK`: the SCO types in `pkt_type`.
    pub const SCO_MASK: u16 = HV1 | HV2 | HV3;
}

/// Everything the bring-up sequence reads back.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ControllerInfo {
    /// Read Local Version Information.
    pub version: LocalVersion,
    /// Read Local Supported Features (+ extended pages).
    pub features: Features,
    /// Read Local Supported Commands.
    pub commands: Commands,
    /// Read BD_ADDR.
    pub bdaddr: BdAddr,
    /// Read Buffer Size: ACL MTU.
    pub acl_mtu: u16,
    /// ACL packets the controller buffers.
    pub acl_pkts: u16,
    /// SCO MTU.
    pub sco_mtu: u16,
    /// SCO packets (0 when Read Voice Setting is unavailable).
    pub sco_pkts: u16,
    /// LE Read Buffer Size: LE MTU (0 = shares the BR/EDR buffers).
    pub le_mtu: u16,
    /// LE packets.
    pub le_pkts: u16,
    /// ISO MTU (LE Read Buffer Size v2).
    pub iso_mtu: u16,
    /// ISO packets.
    pub iso_pkts: u16,
    /// LE Read Local Supported Features.
    pub le_features: LeFeatures,
    /// LE Read Supported States.
    pub le_states: [u8; 8],
    /// Read Class of Device.
    pub dev_class: [u8; 3],
    /// Read Local Name (NUL-padded UTF-8).
    pub name: [u8; MAX_NAME_LENGTH],
    /// Read Voice Setting.
    pub voice_setting: u16,
    /// Read Number of Supported IAC.
    pub num_iac: u8,
    /// Read Inquiry Response Transmit Power Level.
    pub inq_tx_power: i8,
    /// LE Read Advertising Physical Channel Tx Power.
    pub adv_tx_power: i8,
    /// LE Read Transmit Power: minimum.
    pub le_min_tx_power: i8,
    /// LE Read Transmit Power: maximum.
    pub le_max_tx_power: i8,
    /// Read Page Scan Activity: interval.
    pub page_scan_interval: u16,
    /// Read Page Scan Activity: window.
    pub page_scan_window: u16,
    /// Read Page Scan Type.
    pub page_scan_type: u8,
    /// Read Default Erroneous Data Reporting.
    pub err_data_reporting: u8,
    /// Read Stored Link Key: (max keys, keys read).
    pub stored_keys: (u16, u16),
    /// LE Read Filter Accept List Size.
    pub le_accept_list_size: u8,
    /// LE Read Resolving List Size.
    pub le_resolv_list_size: u8,
    /// LE Read Maximum Data Length.
    pub le_max: LeMaxDataLen,
    /// LE Read Suggested Default Data Length: (octets, time).
    pub le_def_data_len: (u16, u16),
    /// LE Read Number of Supported Advertising Sets.
    pub le_num_adv_sets: u8,
    /// ACL packet types the features allow (`hdev->pkt_type`).
    pub pkt_type: u16,
    /// eSCO packet types (`hdev->esco_type`).
    pub esco_type: u16,
}

impl Default for ControllerInfo {
    fn default() -> Self {
        Self::NEW
    }
}

impl ControllerInfo {
    /// The record before any command (`hci_alloc_dev` defaults).
    pub const NEW: Self = Self {
        version: LocalVersion {
            status: 0,
            hci_ver: 0,
            hci_rev: 0,
            lmp_ver: 0,
            manufacturer: 0,
            lmp_subver: 0,
        },
        features: Features {
            pages: [[0; 8]; MAX_PAGES],
            max_page: 0,
        },
        commands: Commands([0; 64]),
        bdaddr: BdAddr::ANY,
        acl_mtu: 0,
        acl_pkts: 0,
        sco_mtu: 0,
        sco_pkts: 0,
        le_mtu: 0,
        le_pkts: 0,
        iso_mtu: 0,
        iso_pkts: 0,
        le_features: LeFeatures([0; 8]),
        le_states: [0; 8],
        dev_class: [0; 3],
        name: [0; MAX_NAME_LENGTH],
        voice_setting: 0,
        num_iac: 0,
        inq_tx_power: TX_POWER_INVALID,
        adv_tx_power: TX_POWER_INVALID,
        le_min_tx_power: TX_POWER_INVALID,
        le_max_tx_power: TX_POWER_INVALID,
        page_scan_interval: 0,
        page_scan_window: 0,
        page_scan_type: 0,
        err_data_reporting: 0,
        stored_keys: (0, 0),
        le_accept_list_size: 0,
        le_resolv_list_size: 0,
        le_max: LeMaxDataLen {
            status: 0,
            tx_len: 0,
            tx_time: 0,
            rx_len: 0,
            rx_time: 0,
        },
        le_def_data_len: (0, 0),
        le_num_adv_sets: 0,
        pkt_type: pkt::DM1 | pkt::DH1 | pkt::HV1,
        esco_type: ESCO_HV1,
    };

    /// The local name up to its first NUL, if it is UTF-8.
    #[must_use]
    pub fn name_str(&self) -> Option<&str> {
        let n = self
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.name.len());
        core::str::from_utf8(&self.name[..n]).ok()
    }

    /// `read_voice_setting_capable`.
    #[must_use]
    pub const fn read_voice_setting_capable(&self, q: Quirks) -> bool {
        self.commands.has(9, 0x04) && !q.contains(Quirks::BROKEN_READ_VOICE_SETTING)
    }

    /// Apply one Command Complete's return parameters, as the matching
    /// `hci_cc_*` handler does, and return the status Linux would hand
    /// the waiting request (the controller's status, or Linux's own
    /// `HCI_ERROR_INVALID_PARAMETERS`/`HCI_ERROR_UNSPECIFIED` for an
    /// unusable reply). Commands without a handler here return their
    /// first byte as status (`hci_cmd_complete_evt`'s fallback).
    pub fn apply(&mut self, op: Opcode, p: &[u8], q: Quirks) -> u8 {
        let Some(&status) = p.first() else {
            // "Unexpected cc 0x%4.4x with no status".
            return ERR_UNSPECIFIED;
        };
        if status != 0 {
            return status;
        }
        macro_rules! or_unspec {
            ($e:expr) => {
                match $e {
                    Some(v) => v,
                    None => return ERR_UNSPECIFIED,
                }
            };
        }
        match op {
            // hci_cc_reset: the volatile state goes back to defaults.
            Opcode::RESET => {
                self.inq_tx_power = TX_POWER_INVALID;
                self.adv_tx_power = TX_POWER_INVALID;
            }
            Opcode::READ_LOCAL_VERSION => self.version = or_unspec!(LocalVersion::parse(p)),
            Opcode::READ_LOCAL_COMMANDS => {
                self.commands = Commands(or_unspec!(rp::LocalCommands::parse(p)).commands);
            }
            Opcode::READ_LOCAL_FEATURES => {
                self.features.pages[0] = or_unspec!(Octets8::parse(p)).bytes;
                self.adjust_packet_types();
            }
            Opcode::READ_LOCAL_EXT_FEATURES => {
                let r = or_unspec!(LocalExtFeatures::parse(p));
                // hci_cc_read_local_ext_features.
                if self.features.max_page < r.max_page
                    && !q.contains(Quirks::BROKEN_LOCAL_EXT_FEATURES_PAGE_2)
                {
                    self.features.max_page = r.max_page;
                }
                if usize::from(r.page) < MAX_PAGES {
                    self.features.pages[usize::from(r.page)] = r.features;
                }
            }
            Opcode::READ_BUFFER_SIZE => {
                let r: BufferSize = or_unspec!(BufferSize::parse(p));
                self.acl_mtu = r.acl_mtu;
                self.sco_mtu = u16::from(r.sco_mtu);
                self.acl_pkts = r.acl_max_pkt;
                self.sco_pkts = r.sco_max_pkt;
                if q.contains(Quirks::FIXUP_BUFFER_SIZE) {
                    self.sco_mtu = 64;
                    self.sco_pkts = 8;
                }
                if !self.read_voice_setting_capable(q) {
                    self.sco_pkts = 0;
                }
                if self.acl_mtu == 0 || self.acl_pkts == 0 {
                    return ERR_INVALID_PARAMETERS;
                }
            }
            Opcode::READ_BD_ADDR => self.bdaddr = or_unspec!(rp::bd_addr(p)).1,
            Opcode::LE_READ_BUFFER_SIZE => {
                let r: LeBufferSize = or_unspec!(LeBufferSize::parse(p));
                self.le_mtu = r.le_mtu;
                self.le_pkts = u16::from(r.le_max_pkt);
                if self.le_mtu != 0 && self.le_mtu < MIN_LE_MTU {
                    return ERR_INVALID_PARAMETERS;
                }
            }
            Opcode::LE_READ_BUFFER_SIZE_V2 => {
                let r: LeBufferSizeV2 = or_unspec!(LeBufferSizeV2::parse(p));
                self.le_mtu = r.acl_mtu;
                self.le_pkts = u16::from(r.acl_max_pkt);
                self.iso_mtu = r.iso_mtu;
                self.iso_pkts = u16::from(r.iso_max_pkt);
                if self.le_mtu != 0 && self.le_mtu < MIN_LE_MTU {
                    return ERR_INVALID_PARAMETERS;
                }
            }
            Opcode::LE_READ_LOCAL_FEATURES => {
                self.le_features = LeFeatures(or_unspec!(Octets8::parse(p)).bytes);
            }
            Opcode::LE_READ_SUPPORTED_STATES => {
                self.le_states = or_unspec!(Octets8::parse(p)).bytes;
            }
            Opcode::READ_CLASS_OF_DEV => self.dev_class = or_unspec!(rp::status_class(p)).1,
            Opcode::READ_LOCAL_NAME => {
                if p.len() < 1 + MAX_NAME_LENGTH {
                    return ERR_UNSPECIFIED;
                }
                self.name.copy_from_slice(&p[1..=MAX_NAME_LENGTH]);
            }
            Opcode::READ_VOICE_SETTING => self.voice_setting = or_unspec!(rp::status_u16(p)).1,
            Opcode::READ_NUM_SUPPORTED_IAC => self.num_iac = or_unspec!(rp::status_u8(p)).1,
            Opcode::READ_INQ_RSP_TX_POWER => {
                self.inq_tx_power = or_unspec!(rp::status_u8(p)).1.cast_signed();
            }
            Opcode::LE_READ_ADV_TX_POWER => {
                self.adv_tx_power = or_unspec!(rp::status_u8(p)).1.cast_signed();
            }
            Opcode::LE_READ_TRANSMIT_POWER => {
                if p.len() < 3 {
                    return ERR_UNSPECIFIED;
                }
                self.le_min_tx_power = p[1].cast_signed();
                self.le_max_tx_power = p[2].cast_signed();
            }
            Opcode::READ_PAGE_SCAN_ACTIVITY => {
                let (_, i, w) = or_unspec!(rp::status_u16x2(p));
                self.page_scan_interval = i;
                self.page_scan_window = w;
            }
            Opcode::READ_PAGE_SCAN_TYPE => self.page_scan_type = or_unspec!(rp::status_u8(p)).1,
            Opcode::READ_DEF_ERR_DATA_REPORTING => {
                self.err_data_reporting = or_unspec!(rp::status_u8(p)).1;
            }
            Opcode::READ_STORED_LINK_KEY => {
                let (_, max, num) = or_unspec!(rp::status_u16x2(p));
                self.stored_keys = (max, num);
            }
            Opcode::LE_READ_ACCEPT_LIST_SIZE => {
                self.le_accept_list_size = or_unspec!(rp::status_u8(p)).1;
            }
            Opcode::LE_READ_RESOLV_LIST_SIZE => {
                self.le_resolv_list_size = or_unspec!(rp::status_u8(p)).1;
            }
            Opcode::LE_READ_MAX_DATA_LEN => self.le_max = or_unspec!(LeMaxDataLen::parse(p)),
            Opcode::LE_READ_DEF_DATA_LEN => {
                let (_, l, t) = or_unspec!(rp::status_u16x2(p));
                self.le_def_data_len = (l, t);
            }
            Opcode::LE_READ_NUM_SUPPORTED_ADV_SETS => {
                self.le_num_adv_sets = or_unspec!(rp::status_u8(p)).1;
            }
            _ => {}
        }
        0
    }

    /// `hci_cc_read_local_features`' packet-type adjustments.
    fn adjust_packet_types(&mut self) {
        let f = &self.features;
        if f.has(lmp::SLOT3) {
            self.pkt_type |= pkt::DM3 | pkt::DH3;
        }
        if f.has(lmp::SLOT5) {
            self.pkt_type |= pkt::DM5 | pkt::DH5;
        }
        if f.has(lmp::HV2) {
            self.pkt_type |= pkt::HV2;
            self.esco_type |= ESCO_HV2;
        }
        if f.has(lmp::HV3) {
            self.pkt_type |= pkt::HV3;
            self.esco_type |= ESCO_HV3;
        }
        if f.esco() {
            self.esco_type |= ESCO_EV3;
        }
        if f.has(lmp::EV4) {
            self.esco_type |= ESCO_EV4;
        }
        if f.has(lmp::EV5) {
            self.esco_type |= ESCO_EV5;
        }
        if f.has(lmp::EDR_ESCO_2M) {
            self.esco_type |= ESCO_2EV3;
        }
        if f.has(lmp::EDR_ESCO_3M) {
            self.esco_type |= ESCO_3EV3;
        }
        if f.has(lmp::EDR_3S_ESCO) {
            self.esco_type |= ESCO_2EV5 | ESCO_3EV5;
        }
    }
}

/// `ESCO_HV1`.
pub const ESCO_HV1: u16 = 0x0001;
/// `ESCO_HV2`.
pub const ESCO_HV2: u16 = 0x0002;
/// `ESCO_HV3`.
pub const ESCO_HV3: u16 = 0x0004;
/// `ESCO_EV3`.
pub const ESCO_EV3: u16 = 0x0008;
/// `ESCO_EV4`.
pub const ESCO_EV4: u16 = 0x0010;
/// `ESCO_EV5`.
pub const ESCO_EV5: u16 = 0x0020;
/// `ESCO_2EV3`.
pub const ESCO_2EV3: u16 = 0x0040;
/// `ESCO_3EV3`.
pub const ESCO_3EV3: u16 = 0x0080;
/// `ESCO_2EV5`.
pub const ESCO_2EV5: u16 = 0x0100;
/// `ESCO_3EV5`.
pub const ESCO_3EV5: u16 = 0x0200;

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn buffer_size_fixups() {
        let mut i = ControllerInfo::NEW;
        let rp = [0, 0xfd, 0x03, 0x40, 0x08, 0, 0x0a, 0];
        assert_eq!(i.apply(Opcode::READ_BUFFER_SIZE, &rp, Quirks::NONE), 0);
        // No Read Voice Setting in the command table: no SCO buffers.
        assert_eq!(
            (i.acl_mtu, i.acl_pkts, i.sco_mtu, i.sco_pkts),
            (1021, 8, 64, 0)
        );
        i.commands.0[9] = 0x04;
        i.apply(
            Opcode::READ_BUFFER_SIZE,
            &[0, 0xfd, 0x03, 0x30, 0x08, 0, 0x02, 0],
            Quirks::FIXUP_BUFFER_SIZE,
        );
        assert_eq!((i.sco_mtu, i.sco_pkts), (64, 8));
        assert_eq!(
            i.apply(
                Opcode::READ_BUFFER_SIZE,
                &[0, 0, 0, 0x30, 0x08, 0, 0x02, 0],
                Quirks::NONE
            ),
            ERR_INVALID_PARAMETERS
        );
        assert_eq!(
            i.apply(Opcode::READ_BUFFER_SIZE, &[0, 1], Quirks::NONE),
            ERR_UNSPECIFIED
        );
        assert_eq!(
            i.apply(Opcode::READ_BUFFER_SIZE, &[0x0c], Quirks::NONE),
            0x0c
        );
        assert_eq!(i.apply(Opcode(0xfc01), &[], Quirks::NONE), ERR_UNSPECIFIED);
    }

    #[test]
    fn le_mtu_minimum_and_ext_pages() {
        let mut i = ControllerInfo::NEW;
        assert_eq!(
            i.apply(Opcode::LE_READ_BUFFER_SIZE, &[0, 26, 0, 4], Quirks::NONE),
            ERR_INVALID_PARAMETERS
        );
        assert_eq!(
            i.apply(Opcode::LE_READ_BUFFER_SIZE, &[0, 0, 0, 0], Quirks::NONE),
            0
        );
        assert_eq!(
            i.apply(Opcode::LE_READ_BUFFER_SIZE, &[0, 27, 0, 4], Quirks::NONE),
            0
        );
        assert_eq!((i.le_mtu, i.le_pkts), (27, 4));
        let ext = [0, 1, 2, 9, 9, 9, 9, 9, 9, 9, 9];
        i.apply(
            Opcode::READ_LOCAL_EXT_FEATURES,
            &ext,
            Quirks::BROKEN_LOCAL_EXT_FEATURES_PAGE_2,
        );
        assert_eq!(i.features.max_page, 0);
        assert_eq!(i.features.pages[1], [9; 8]);
        i.apply(Opcode::READ_LOCAL_EXT_FEATURES, &ext, Quirks::NONE);
        assert_eq!(i.features.max_page, 2);
        // A page beyond HCI_MAX_PAGES is ignored, not an index out of range.
        i.apply(
            Opcode::READ_LOCAL_EXT_FEATURES,
            &[0, 5, 5, 1, 1, 1, 1, 1, 1, 1, 1],
            Quirks::NONE,
        );
        assert_eq!(i.features.max_page, 5);
    }

    #[test]
    fn features_set_packet_types() {
        let mut i = ControllerInfo::NEW;
        i.apply(
            Opcode::READ_LOCAL_FEATURES,
            &[0, 0xff, 0x3f, 0, 0x80, 0x03, 0xe0, 0, 0],
            Quirks::NONE,
        );
        assert_eq!(
            i.pkt_type & (pkt::DM5 | pkt::DH3 | pkt::HV3),
            pkt::DM5 | pkt::DH3 | pkt::HV3
        );
        assert_eq!(
            i.esco_type & (ESCO_EV3 | ESCO_EV5 | ESCO_3EV5),
            ESCO_EV3 | ESCO_EV5 | ESCO_3EV5
        );
    }

    proptest! {
        /// `apply` is total, and a non-zero controller status never
        /// changes the record.
        #[test]
        fn apply_total(op in any::<u16>(), p in proptest::collection::vec(any::<u8>(), 0..300), q in any::<u64>()) {
            let mut i = ControllerInfo::NEW;
            let before = i.clone();
            let s = i.apply(Opcode(op), &p, Quirks(q));
            if p.first().is_some_and(|&b| b != 0) {
                prop_assert_eq!(s, p[0]);
                prop_assert_eq!(&i, &before);
            }
            if Opcode(op) == Opcode::READ_BUFFER_SIZE && s == 0 {
                prop_assert!(i.acl_mtu > 0 && i.acl_pkts > 0);
            }
        }
    }
}
