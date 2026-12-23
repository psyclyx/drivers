//! Command opcodes: `OGF << 10 | OCF` (Vol 4 Part E §5.4.1), with the
//! values and names of Linux's `HCI_OP_*` defines.

use core::fmt;

/// A command opcode.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct Opcode(pub u16);

impl Opcode {
    /// `hci_opcode_pack(ogf, ocf)`. `ocf` is truncated to 10 bits, `ogf`
    /// to 6.
    #[inline]
    #[must_use]
    pub const fn new(ogf: u8, ocf: u16) -> Self {
        Self(((ogf as u16 & 0x3f) << 10) | (ocf & 0x03ff))
    }
    /// `hci_opcode_ogf`.
    #[inline]
    #[must_use]
    pub const fn ogf(self) -> u8 {
        (self.0 >> 10) as u8
    }
    /// `hci_opcode_ocf`.
    #[inline]
    #[must_use]
    pub const fn ocf(self) -> u16 {
        self.0 & 0x03ff
    }
    /// Is this the "no operation" opcode a controller uses in a Command
    /// Complete/Status that only returns command credits?
    #[inline]
    #[must_use]
    pub const fn is_nop(self) -> bool {
        self.0 == 0
    }

    /// `HCI_OP_INQUIRY`.
    pub const INQUIRY: Self = Self(0x0401);
    /// `HCI_OP_INQUIRY_CANCEL`.
    pub const INQUIRY_CANCEL: Self = Self(0x0402);
    /// `HCI_OP_CREATE_CONN`.
    pub const CREATE_CONN: Self = Self(0x0405);
    /// `HCI_OP_DISCONNECT`.
    pub const DISCONNECT: Self = Self(0x0406);
    /// `HCI_OP_CREATE_CONN_CANCEL`.
    pub const CREATE_CONN_CANCEL: Self = Self(0x0408);
    /// `HCI_OP_ACCEPT_CONN_REQ`.
    pub const ACCEPT_CONN_REQ: Self = Self(0x0409);
    /// `HCI_OP_WRITE_DEF_LINK_POLICY`.
    pub const WRITE_DEF_LINK_POLICY: Self = Self(0x080f);
    /// `HCI_OP_SET_EVENT_MASK`.
    pub const SET_EVENT_MASK: Self = Self(0x0c01);
    /// `HCI_OP_RESET`.
    pub const RESET: Self = Self(0x0c03);
    /// `HCI_OP_SET_EVENT_FLT`.
    pub const SET_EVENT_FLT: Self = Self(0x0c05);
    /// `HCI_OP_READ_STORED_LINK_KEY`.
    pub const READ_STORED_LINK_KEY: Self = Self(0x0c0d);
    /// `HCI_OP_DELETE_STORED_LINK_KEY`.
    pub const DELETE_STORED_LINK_KEY: Self = Self(0x0c12);
    /// `HCI_OP_WRITE_LOCAL_NAME`.
    pub const WRITE_LOCAL_NAME: Self = Self(0x0c13);
    /// `HCI_OP_READ_LOCAL_NAME`.
    pub const READ_LOCAL_NAME: Self = Self(0x0c14);
    /// `HCI_OP_WRITE_CA_TIMEOUT`.
    pub const WRITE_CA_TIMEOUT: Self = Self(0x0c16);
    /// `HCI_OP_WRITE_SCAN_ENABLE`.
    pub const WRITE_SCAN_ENABLE: Self = Self(0x0c1a);
    /// `HCI_OP_READ_PAGE_SCAN_ACTIVITY`.
    pub const READ_PAGE_SCAN_ACTIVITY: Self = Self(0x0c1b);
    /// `HCI_OP_WRITE_AUTH_ENABLE`.
    pub const WRITE_AUTH_ENABLE: Self = Self(0x0c20);
    /// `HCI_OP_READ_CLASS_OF_DEV`.
    pub const READ_CLASS_OF_DEV: Self = Self(0x0c23);
    /// `HCI_OP_READ_VOICE_SETTING`.
    pub const READ_VOICE_SETTING: Self = Self(0x0c25);
    /// `HCI_OP_WRITE_SYNC_FLOWCTL`.
    pub const WRITE_SYNC_FLOWCTL: Self = Self(0x0c2f);
    /// `HCI_OP_READ_NUM_SUPPORTED_IAC`.
    pub const READ_NUM_SUPPORTED_IAC: Self = Self(0x0c38);
    /// `HCI_OP_READ_CURRENT_IAC_LAP`.
    pub const READ_CURRENT_IAC_LAP: Self = Self(0x0c39);
    /// `HCI_OP_WRITE_INQUIRY_MODE`.
    pub const WRITE_INQUIRY_MODE: Self = Self(0x0c45);
    /// `HCI_OP_READ_PAGE_SCAN_TYPE`.
    pub const READ_PAGE_SCAN_TYPE: Self = Self(0x0c46);
    /// `HCI_OP_WRITE_EIR`.
    pub const WRITE_EIR: Self = Self(0x0c52);
    /// `HCI_OP_WRITE_SSP_MODE`.
    pub const WRITE_SSP_MODE: Self = Self(0x0c56);
    /// `HCI_OP_READ_INQ_RSP_TX_POWER`.
    pub const READ_INQ_RSP_TX_POWER: Self = Self(0x0c58);
    /// `HCI_OP_READ_DEF_ERR_DATA_REPORTING`.
    pub const READ_DEF_ERR_DATA_REPORTING: Self = Self(0x0c5a);
    /// `HCI_OP_WRITE_DEF_ERR_DATA_REPORTING`.
    pub const WRITE_DEF_ERR_DATA_REPORTING: Self = Self(0x0c5b);
    /// `HCI_OP_SET_EVENT_MASK_PAGE_2`.
    pub const SET_EVENT_MASK_PAGE_2: Self = Self(0x0c63);
    /// `HCI_OP_WRITE_LE_HOST_SUPPORTED`.
    pub const WRITE_LE_HOST_SUPPORTED: Self = Self(0x0c6d);
    /// `HCI_OP_READ_SYNC_TRAIN_PARAMS`.
    pub const READ_SYNC_TRAIN_PARAMS: Self = Self(0x0c77);
    /// `HCI_OP_WRITE_SC_SUPPORT`.
    pub const WRITE_SC_SUPPORT: Self = Self(0x0c7a);
    /// `HCI_OP_READ_LOCAL_VERSION`.
    pub const READ_LOCAL_VERSION: Self = Self(0x1001);
    /// `HCI_OP_READ_LOCAL_COMMANDS`.
    pub const READ_LOCAL_COMMANDS: Self = Self(0x1002);
    /// `HCI_OP_READ_LOCAL_FEATURES`.
    pub const READ_LOCAL_FEATURES: Self = Self(0x1003);
    /// `HCI_OP_READ_LOCAL_EXT_FEATURES`.
    pub const READ_LOCAL_EXT_FEATURES: Self = Self(0x1004);
    /// `HCI_OP_READ_BUFFER_SIZE`.
    pub const READ_BUFFER_SIZE: Self = Self(0x1005);
    /// `HCI_OP_READ_BD_ADDR`.
    pub const READ_BD_ADDR: Self = Self(0x1009);
    /// `HCI_OP_READ_LOCAL_PAIRING_OPTS`.
    pub const READ_LOCAL_PAIRING_OPTS: Self = Self(0x100c);
    /// `HCI_OP_GET_MWS_TRANSPORT_CONFIG`.
    pub const GET_MWS_TRANSPORT_CONFIG: Self = Self(0x140c);
    /// `HCI_OP_LE_SET_EVENT_MASK`.
    pub const LE_SET_EVENT_MASK: Self = Self(0x2001);
    /// `HCI_OP_LE_READ_BUFFER_SIZE`.
    pub const LE_READ_BUFFER_SIZE: Self = Self(0x2002);
    /// `HCI_OP_LE_READ_LOCAL_FEATURES`.
    pub const LE_READ_LOCAL_FEATURES: Self = Self(0x2003);
    /// `HCI_OP_LE_READ_ADV_TX_POWER`.
    pub const LE_READ_ADV_TX_POWER: Self = Self(0x2007);
    /// `HCI_OP_LE_SET_SCAN_PARAM`.
    pub const LE_SET_SCAN_PARAM: Self = Self(0x200b);
    /// `HCI_OP_LE_SET_SCAN_ENABLE`.
    pub const LE_SET_SCAN_ENABLE: Self = Self(0x200c);
    /// `HCI_OP_LE_SET_EXT_SCAN_PARAMS`.
    pub const LE_SET_EXT_SCAN_PARAMS: Self = Self(0x2041);
    /// `HCI_OP_LE_SET_EXT_SCAN_ENABLE`.
    pub const LE_SET_EXT_SCAN_ENABLE: Self = Self(0x2042);
    /// `HCI_OP_LE_CREATE_CONN`.
    pub const LE_CREATE_CONN: Self = Self(0x200d);
    /// `HCI_OP_LE_CREATE_CONN_CANCEL`.
    pub const LE_CREATE_CONN_CANCEL: Self = Self(0x200e);
    /// `HCI_OP_LE_READ_ACCEPT_LIST_SIZE`.
    pub const LE_READ_ACCEPT_LIST_SIZE: Self = Self(0x200f);
    /// `HCI_OP_LE_CLEAR_ACCEPT_LIST`.
    pub const LE_CLEAR_ACCEPT_LIST: Self = Self(0x2010);
    /// `HCI_OP_LE_READ_SUPPORTED_STATES`.
    pub const LE_READ_SUPPORTED_STATES: Self = Self(0x201c);
    /// `HCI_OP_LE_READ_DEF_DATA_LEN`.
    pub const LE_READ_DEF_DATA_LEN: Self = Self(0x2023);
    /// `HCI_OP_LE_WRITE_DEF_DATA_LEN`.
    pub const LE_WRITE_DEF_DATA_LEN: Self = Self(0x2024);
    /// `HCI_OP_LE_CLEAR_RESOLV_LIST`.
    pub const LE_CLEAR_RESOLV_LIST: Self = Self(0x2029);
    /// `HCI_OP_LE_READ_RESOLV_LIST_SIZE`.
    pub const LE_READ_RESOLV_LIST_SIZE: Self = Self(0x202a);
    /// `HCI_OP_LE_SET_RPA_TIMEOUT`.
    pub const LE_SET_RPA_TIMEOUT: Self = Self(0x202e);
    /// `HCI_OP_LE_READ_MAX_DATA_LEN`.
    pub const LE_READ_MAX_DATA_LEN: Self = Self(0x202f);
    /// `HCI_OP_LE_SET_DEFAULT_PHY`.
    pub const LE_SET_DEFAULT_PHY: Self = Self(0x2031);
    /// `HCI_OP_LE_READ_NUM_SUPPORTED_ADV_SETS`.
    pub const LE_READ_NUM_SUPPORTED_ADV_SETS: Self = Self(0x203b);
    /// `HCI_OP_LE_READ_TRANSMIT_POWER`.
    pub const LE_READ_TRANSMIT_POWER: Self = Self(0x204b);
    /// `HCI_OP_LE_READ_BUFFER_SIZE_V2`.
    pub const LE_READ_BUFFER_SIZE_V2: Self = Self(0x2060);
    /// `HCI_OP_LE_SET_HOST_FEATURE`.
    pub const LE_SET_HOST_FEATURE: Self = Self(0x2074);
    /// `HCI_OP_LE_SET_HOST_FEATURE_V2`.
    pub const LE_SET_HOST_FEATURE_V2: Self = Self(0x2097);
}

impl fmt::Debug for Opcode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Opcode({:#06x})", self.0)
    }
}

impl fmt::Display for Opcode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:#06x}", self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_split() {
        assert_eq!(Opcode::RESET.ogf(), 0x03);
        assert_eq!(Opcode::RESET.ocf(), 0x003);
        assert_eq!(Opcode::new(0x08, 0x0d), Opcode::LE_CREATE_CONN);
        assert_eq!(Opcode::new(0x04, 0x09), Opcode::READ_BD_ADDR);
    }

    proptest! {
        #[test]
        fn pack_unpack(v in any::<u16>()) {
            let o = Opcode(v);
            prop_assert_eq!(Opcode::new(o.ogf(), o.ocf()), o);
        }
    }
}
