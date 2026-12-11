//! `HCI_QUIRK_*` (`include/net/bluetooth/hci.h`): the per-controller
//! deviations a transport driver declares before (or during) setup, with
//! Linux's bit numbers (the enum's ordinal values).
//!
//! The quirk set lives in [`Config::quirks`](crate::Config::quirks); a
//! transport driver (`pure-btusb`'s `BTUSB_*` → `HCI_QUIRK_*` mapping) or a
//! vendor setup hook fills it, and the bring-up sequence reads it where
//! `hci_sync.c` calls `hci_test_quirk`.

use pure_hw::flags;

flags! {
    /// `HCI_QUIRK_*`, bit-compatible with Linux's enum.
    pub struct Quirks(u64) {
        /// Send HCI Reset when closing the transport instead of when
        /// opening it.
        RESET_ON_CLOSE = 0, "HCI_QUIRK_RESET_ON_CLOSE";
        /// Raw-only device; stays unconfigured.
        RAW_DEVICE = 1, "HCI_QUIRK_RAW_DEVICE";
        /// Correct the SCO buffer sizes from Read Buffer Size (64 bytes, 8 packets).
        FIXUP_BUFFER_SIZE = 2, "HCI_QUIRK_FIXUP_BUFFER_SIZE";
        /// Assume Inquiry Result with RSSI works although not advertised.
        FIXUP_INQUIRY_MODE = 3, "HCI_QUIRK_FIXUP_INQUIRY_MODE";
        /// Read Local Supported Commands is not supported.
        BROKEN_LOCAL_COMMANDS = 4, "HCI_QUIRK_BROKEN_LOCAL_COMMANDS";
        /// Stored link key commands are advertised but not supported.
        BROKEN_STORED_LINK_KEY = 5, "HCI_QUIRK_BROKEN_STORED_LINK_KEY";
        /// An external configuration step is required.
        EXTERNAL_CONFIG = 6, "HCI_QUIRK_EXTERNAL_CONFIG";
        /// The public address from Read BD Address is invalid.
        INVALID_BDADDR = 7, "HCI_QUIRK_INVALID_BDADDR";
        /// The public address comes from the `local-bd-address` property.
        USE_BDADDR_PROPERTY = 8, "HCI_QUIRK_USE_BDADDR_PROPERTY";
        /// That property is big-endian.
        BDADDR_PROPERTY_BROKEN = 9, "HCI_QUIRK_BDADDR_PROPERTY_BROKEN";
        /// Duplicate filtering is by address; restart scanning for RSSI updates.
        STRICT_DUPLICATE_FILTER = 10, "HCI_QUIRK_STRICT_DUPLICATE_FILTER";
        /// LE scan and BR/EDR inquiry run simultaneously.
        SIMULTANEOUS_DISCOVERY = 11, "HCI_QUIRK_SIMULTANEOUS_DISCOVERY";
        /// Diagnostic mode does not survive HCI Reset.
        NON_PERSISTENT_DIAG = 12, "HCI_QUIRK_NON_PERSISTENT_DIAG";
        /// Run setup on every open.
        NON_PERSISTENT_SETUP = 13, "HCI_QUIRK_NON_PERSISTENT_SETUP";
        /// Wideband speech is supported.
        WIDEBAND_SPEECH_SUPPORTED = 14, "HCI_QUIRK_WIDEBAND_SPEECH_SUPPORTED";
        /// Synchronous flow control is supported.
        SYNC_FLOWCTL_SUPPORTED = 15, "HCI_QUIRK_SYNC_FLOWCTL_SUPPORTED";
        /// LE Read Supported States is unreliable.
        BROKEN_LE_STATES = 16, "HCI_QUIRK_BROKEN_LE_STATES";
        /// Erroneous data reporting commands lock the controller up.
        BROKEN_ERR_DATA_REPORTING = 17, "HCI_QUIRK_BROKEN_ERR_DATA_REPORTING";
        /// No suspend notifier.
        NO_SUSPEND_NOTIFIER = 18, "HCI_QUIRK_NO_SUSPEND_NOTIFIER";
        /// LE Read Transmit Power is advertised but broken.
        BROKEN_READ_TRANSMIT_POWER = 19, "HCI_QUIRK_BROKEN_READ_TRANSMIT_POWER";
        /// Set Event Filter "clear all" locks the controller up.
        BROKEN_FILTER_CLEAR_ALL = 20, "HCI_QUIRK_BROKEN_FILTER_CLEAR_ALL";
        /// Enhanced Setup Synchronous Connection is broken.
        BROKEN_ENHANCED_SETUP_SYNC_CONN = 21, "HCI_QUIRK_BROKEN_ENHANCED_SETUP_SYNC_CONN";
        /// Extended scanning is advertised but broken.
        BROKEN_EXT_SCAN = 22, "HCI_QUIRK_BROKEN_EXT_SCAN";
        /// Get MWS Transport Layer Configuration is broken.
        BROKEN_MWS_TRANSPORT_CONFIG = 23, "HCI_QUIRK_BROKEN_MWS_TRANSPORT_CONFIG";
        /// Ignore local extended feature pages above 1.
        BROKEN_LOCAL_EXT_FEATURES_PAGE_2 = 24, "HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2";
        /// LE Set RPA Timeout is advertised but broken.
        BROKEN_SET_RPA_TIMEOUT = 25, "HCI_QUIRK_BROKEN_SET_RPA_TIMEOUT";
        /// LE Extended Create Connection is advertised but broken.
        BROKEN_EXT_CREATE_CONN = 26, "HCI_QUIRK_BROKEN_EXT_CREATE_CONN";
        /// Write Authenticated Payload Timeout breaks pairing.
        BROKEN_WRITE_AUTH_PAYLOAD_TIMEOUT = 27, "HCI_QUIRK_BROKEN_WRITE_AUTH_PAYLOAD_TIMEOUT";
        /// MSFT extension address filters are supported.
        USE_MSFT_EXT_ADDRESS_FILTER = 28, "HCI_QUIRK_USE_MSFT_EXT_ADDRESS_FILTER";
        /// LE Coded PHY must not be used.
        BROKEN_LE_CODED = 29, "HCI_QUIRK_BROKEN_LE_CODED";
        /// Read Encryption Key Size is advertised but broken.
        BROKEN_READ_ENC_KEY_SIZE = 30, "HCI_QUIRK_BROKEN_READ_ENC_KEY_SIZE";
        /// Discard reserved PHY bits in extended advertising reports.
        FIXUP_LE_EXT_ADV_REPORT_PHY = 31, "HCI_QUIRK_FIXUP_LE_EXT_ADV_REPORT_PHY";
        /// Read Voice Setting is advertised but broken.
        BROKEN_READ_VOICE_SETTING = 32, "HCI_QUIRK_BROKEN_READ_VOICE_SETTING";
        /// Read Page Scan Type is advertised but broken.
        BROKEN_READ_PAGE_SCAN_TYPE = 33, "HCI_QUIRK_BROKEN_READ_PAGE_SCAN_TYPE";
    }
}

/// `hci_broken_table[]` (`hci_dev_setup_sync`): the quirks Linux warns
/// about after setup, with its messages.
pub const BROKEN_TABLE: &[(Quirks, &str)] = &[
    (
        Quirks::BROKEN_LOCAL_COMMANDS,
        "HCI Read Local Supported Commands not supported",
    ),
    (
        Quirks::BROKEN_STORED_LINK_KEY,
        "HCI Delete Stored Link Key command is advertised, but not supported.",
    ),
    (
        Quirks::BROKEN_ERR_DATA_REPORTING,
        "HCI Read Default Erroneous Data Reporting command is advertised, but not supported.",
    ),
    (
        Quirks::BROKEN_READ_TRANSMIT_POWER,
        "HCI Read Transmit Power Level command is advertised, but not supported.",
    ),
    (
        Quirks::BROKEN_FILTER_CLEAR_ALL,
        "HCI Set Event Filter command not supported.",
    ),
    (
        Quirks::BROKEN_ENHANCED_SETUP_SYNC_CONN,
        "HCI Enhanced Setup Synchronous Connection command is advertised, but not supported.",
    ),
    (
        Quirks::BROKEN_SET_RPA_TIMEOUT,
        "HCI LE Set Random Private Address Timeout command is advertised, but not supported.",
    ),
    (
        Quirks::BROKEN_EXT_CREATE_CONN,
        "HCI LE Extended Create Connection command is advertised, but not supported.",
    ),
    (
        Quirks::BROKEN_WRITE_AUTH_PAYLOAD_TIMEOUT,
        "HCI WRITE AUTH PAYLOAD TIMEOUT command leads to unexpected SMP errors when pairing and will not be used.",
    ),
    (
        Quirks::BROKEN_LE_CODED,
        "HCI LE Coded PHY feature bit is set, but its usage is not supported.",
    ),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ordinals_match_hci_h() {
        // The enum has 34 members, __HCI_NUM_QUIRKS == 34.
        assert_eq!(Quirks::ALL.len(), 34);
        for (i, (q, _, linux)) in Quirks::ALL.iter().enumerate() {
            assert_eq!(q.0, 1u64 << i, "{linux}");
            assert!(linux.starts_with("HCI_QUIRK_"));
        }
        assert_eq!(Quirks::BROKEN_READ_PAGE_SCAN_TYPE.0, 1 << 33);
        assert_eq!(BROKEN_TABLE.len(), 10);
    }
}
