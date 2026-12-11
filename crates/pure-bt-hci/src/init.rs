//! The decisions of the bring-up sequence (`hci_init1_sync` ..
//! `hci_init4_sync` in `net/bluetooth/hci_sync.c`) as pure functions of
//! what the controller reported, the quirks and the host's settings.
//! [`Controller::init`](crate::Controller::init) runs the commands; this
//! module decides which commands and with which parameters, so the
//! choices can be tested and proved without a controller.

use crate::info::{ControllerInfo, VER_1_1, VER_1_2};
use crate::quirks::Quirks;
use crate::wire::features::{le, lmp};

/// The host-side switches Linux keeps as `hci_dev` flags (set by the
/// management interface, `bluetoothd`), with the values they have when
/// a controller is first brought up (`hci_register_dev` sets only
/// `HCI_BREDR_ENABLED`; `HCI_SSP_ENABLED`, `HCI_LE_ENABLED` and the rest
/// arrive later through mgmt).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Host {
    /// `HCI_BREDR_ENABLED`.
    pub bredr: bool,
    /// `HCI_LE_ENABLED`.
    pub le: bool,
    /// `HCI_SSP_ENABLED`.
    pub ssp: bool,
    /// `HCI_SC_ENABLED`.
    pub sc: bool,
    /// `HCI_LINK_SECURITY`.
    pub link_security: bool,
    /// `HCI_WIDEBAND_SPEECH_ENABLED`.
    pub wideband_speech: bool,
    /// The host is suspended (`hdev->suspended`): Disconnection Complete
    /// and Mode Change stay masked.
    pub suspended: bool,
    /// `hdev->rpa_timeout` in seconds (`HCI_DEFAULT_RPA_TIMEOUT`, 900).
    pub rpa_timeout: u16,
}

impl Host {
    /// The flags at the first open (`HCI_SETUP`).
    pub const LINUX: Self = Self {
        bredr: true,
        le: false,
        ssp: false,
        sc: false,
        link_security: false,
        wideband_speech: false,
        suspended: false,
        rpa_timeout: 15 * 60,
    };
    /// What `bluetoothd` turns on with its default `main.conf` before
    /// powering the controller (SSP, LE, Secure Connections).
    pub const BLUETOOTHD: Self = Self {
        le: true,
        ssp: true,
        sc: true,
        ..Self::LINUX
    };
}

impl Default for Host {
    fn default() -> Self {
        Self::LINUX
    }
}

/// `hci_read_local_cmds_sync`: Bluetooth 1.2+ unless quirked.
#[must_use]
pub const fn read_local_commands(i: &ControllerInfo, q: Quirks) -> bool {
    i.version.hci_ver > VER_1_1 && !q.contains(Quirks::BROKEN_LOCAL_COMMANDS)
}

/// `hci_write_ssp_mode_1_sync`.
#[must_use]
pub const fn write_ssp_mode(i: &ControllerInfo, h: &Host) -> bool {
    i.features.ssp() && h.ssp
}

/// `hci_write_eir_sync`: clear the EIR when SSP is capable but off.
#[must_use]
pub const fn write_eir(i: &ControllerInfo, h: &Host) -> bool {
    i.features.ssp() && !h.ssp
}

/// `hci_write_inquiry_mode_sync`: the mode to write, if any (2 = with
/// extended results, 1 = with RSSI).
#[must_use]
pub const fn inquiry_mode(i: &ControllerInfo, q: Quirks) -> Option<u8> {
    if !i.features.inq_rssi() && !q.contains(Quirks::FIXUP_INQUIRY_MODE) {
        return None;
    }
    Some(if i.features.ext_inq() { 0x02 } else { 0x01 })
}

/// `hci_write_auth_enable_sync`: the value to write when the
/// `HCI_LINK_SECURITY` setting differs from the controller's `HCI_AUTH`
/// state (`auth_on`).
#[must_use]
pub const fn auth_enable(h: &Host, auth_on: bool) -> Option<u8> {
    if h.link_security == auth_on {
        None
    } else {
        Some(h.link_security as u8)
    }
}

/// `hci_write_sync_flowctl_sync`.
#[must_use]
pub const fn write_sync_flowctl(i: &ControllerInfo, q: Quirks) -> bool {
    i.features.sco() && i.commands.has(10, 1 << 4) && q.contains(Quirks::SYNC_FLOWCTL_SUPPORTED)
}

/// `hci_le_read_buffer_size_sync`: use v2 when ISO capable and listed.
#[must_use]
pub const fn le_buffer_size_v2(i: &ControllerInfo) -> bool {
    i.le_features.iso() && i.commands.has(41, 0x20)
}

/// `hci_set_event_mask_sync`: the page-1 event mask, `None` for a pre-1.2
/// controller ("CSR 1.1 dongles does not accept any bitfield").
#[must_use]
#[allow(clippy::many_single_char_names)]
pub fn event_mask(i: &ControllerInfo, q: Quirks, h: &Host) -> Option<[u8; 8]> {
    if i.version.hci_ver < VER_1_2 {
        return None;
    }
    let f = &i.features;
    let mut e = [0xff, 0xff, 0xfb, 0xff, 0x00, 0x00, 0x00, 0x00];
    if f.bredr() {
        e[4] |= 0x01; // Flow Specification Complete
        if h.suspended {
            e[0] &= 0xef;
            e[2] &= 0xf7;
        }
    } else {
        e = [0; 8];
        e[1] |= 0x20 | 0x40 | 0x80; // Command Complete/Status, Hardware Error
        if i.commands.has(0, 0x20) {
            if !h.suspended {
                e[0] |= 0x10; // Disconnection Complete
            }
            e[2] |= 0x04; // Number of Completed Packets
            e[3] |= 0x02; // Data Buffer Overflow
        }
        if i.commands.has(2, 0x80) {
            e[1] |= 0x08; // Read Remote Version Information Complete
        }
        if i.le_features.has(le::ENCRYPTION) {
            e[0] |= 0x80; // Encryption Change
            e[5] |= 0x80; // Encryption Key Refresh Complete
        }
    }
    if f.inq_rssi() || q.contains(Quirks::FIXUP_INQUIRY_MODE) {
        e[4] |= 0x02;
    }
    if f.ext_features() {
        e[4] |= 0x04;
    }
    if f.esco() {
        e[5] |= 0x08 | 0x10;
    }
    if f.has(lmp::SNIFF_SUBR) {
        e[5] |= 0x20;
    }
    if f.has(lmp::PAUSE_ENC) {
        e[5] |= 0x80;
    }
    if f.ext_inq() {
        e[5] |= 0x40;
    }
    if f.has(lmp::NO_FLUSH) {
        e[7] |= 0x01;
    }
    if f.has(lmp::LSTO) {
        e[6] |= 0x80;
    }
    if f.ssp() {
        e[6] |= 0x01 | 0x02 | 0x04 | 0x08 | 0x10 | 0x20;
        e[7] |= 0x04 | 0x08 | 0x10;
    }
    if f.le() {
        e[7] |= 0x20; // LE Meta-Event
    }
    Some(e)
}

/// `hci_read_stored_link_key_sync`.
#[must_use]
pub const fn read_stored_link_key(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(6, 0x20) && !q.contains(Quirks::BROKEN_STORED_LINK_KEY)
}

/// `hci_delete_stored_link_key_sync`.
#[must_use]
pub const fn delete_stored_link_key(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(6, 0x80) && !q.contains(Quirks::BROKEN_STORED_LINK_KEY)
}

/// `hci_setup_link_policy_sync`: the default link policy, if the command
/// is supported.
#[must_use]
pub const fn link_policy(i: &ControllerInfo) -> Option<u16> {
    if !i.commands.has(5, 0x10) {
        return None;
    }
    let f = &i.features;
    let mut p = 0u16;
    if f.has(lmp::RSWITCH) {
        p |= 0x0001; // HCI_LP_RSWITCH
    }
    if f.has(lmp::HOLD) {
        p |= 0x0002;
    }
    if f.has(lmp::SNIFF) {
        p |= 0x0004;
    }
    if f.has(lmp::PARK) {
        p |= 0x0008;
    }
    Some(p)
}

/// `hci_read_def_err_data_reporting_sync`.
#[must_use]
pub const fn read_err_data_reporting(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(18, 0x04)
        && i.features.has(lmp::ERR_DATA_REPORTING)
        && !q.contains(Quirks::BROKEN_ERR_DATA_REPORTING)
}

/// `hci_set_err_data_report_sync`: the value to write, if it differs.
#[must_use]
pub const fn write_err_data_reporting(i: &ControllerInfo, q: Quirks, h: &Host) -> Option<u8> {
    if !i.commands.has(18, 0x08)
        || !i.features.has(lmp::ERR_DATA_REPORTING)
        || q.contains(Quirks::BROKEN_ERR_DATA_REPORTING)
    {
        return None;
    }
    let want = h.wideband_speech as u8;
    if want == i.err_data_reporting {
        None
    } else {
        Some(want)
    }
}

/// `hci_read_page_scan_type_sync`.
#[must_use]
pub const fn read_page_scan_type(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(13, 0x01) && !q.contains(Quirks::BROKEN_READ_PAGE_SCAN_TYPE)
}

/// `hci_read_local_ext_features_all_sync`: pages `2..` up to
/// `min(max_page, HCI_MAX_PAGES - 1)`, as a range.
#[must_use]
pub fn ext_feature_pages(i: &ControllerInfo) -> core::ops::Range<u8> {
    if !i.features.ext_features() {
        return 2..2;
    }
    let last = i
        .features
        .max_page
        .min(crate::wire::features::MAX_PAGES as u8 - 1);
    2..last.saturating_add(1).max(2)
}

/// `use_enhanced_conn_complete`.
#[must_use]
pub const fn use_enhanced_conn_complete(i: &ControllerInfo, q: Quirks) -> bool {
    (i.le_features.ll_privacy() || i.le_features.ext_adv())
        && !q.contains(Quirks::BROKEN_EXT_CREATE_CONN)
}

/// `use_ext_scan`.
#[must_use]
pub const fn use_ext_scan(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(37, 0x20) && i.commands.has(37, 0x40) && !q.contains(Quirks::BROKEN_EXT_SCAN)
}

/// `hci_le_set_event_mask_sync` (the bits this crate's LE feature view
/// can decide; Channel Sounding and Shorter Connection Intervals need LE
/// feature octets past 8 and stay off, see the README).
#[must_use]
pub fn le_event_mask(i: &ControllerInfo, q: Quirks) -> [u8; 8] {
    let lf = &i.le_features;
    let c = &i.commands;
    let mut e = [0u8; 8];
    if lf.has(le::ENCRYPTION) {
        e[0] |= 0x10;
    }
    if lf.has(le::CONN_PARAM_REQ_PROC) {
        e[0] |= 0x20;
    }
    if lf.has(le::DATA_LEN_EXT) {
        e[0] |= 0x40;
    }
    if use_enhanced_conn_complete(i, q) {
        e[1] |= 0x02;
    }
    if lf.has(le::EXT_SCAN_POLICY) {
        e[1] |= 0x04;
    }
    if lf.has(le::CHAN_SEL_ALG2) {
        e[2] |= 0x08;
    }
    if c.has(26, 0x08) {
        e[0] |= 0x02; // LE Advertising Report
    }
    if c.has(26, 0x10) {
        e[0] |= 0x01; // LE Connection Complete
    }
    if c.has(27, 0x04) {
        e[0] |= 0x04;
    }
    if c.has(27, 0x20) {
        e[0] |= 0x08;
    }
    if c.has(34, 0x02) {
        e[0] |= 0x80;
    }
    if c.has(34, 0x04) {
        e[1] |= 0x01;
    }
    if c.has(35, 0x20 | 0x40) {
        e[1] |= 0x08;
    }
    if use_ext_scan(i, q) {
        e[1] |= 0x10;
    }
    if lf.ext_adv() {
        e[2] |= 0x02;
    }
    if lf.has(le::PAST_RECEIVER) {
        e[2] |= 0x80;
    }
    if lf.cis() {
        e[3] |= 0x01;
        if lf.has(le::CIS_PERIPHERAL) {
            e[3] |= 0x02;
        }
    }
    if lf.bis() {
        e[1] |= 0x20 | 0x40 | 0x80;
        e[3] |= 0x04 | 0x08 | 0x10 | 0x20;
        e[4] |= 0x02;
    }
    if lf.ll_ext_feature() {
        e[5] |= 1 << 2;
    }
    if lf.cs() {
        e[5] |= 0x08 | 0x10 | 0x20 | 0x40 | 0x80;
        e[6] |= 0x01 | 0x02 | 0x04;
    }
    e
}

/// `hci_le_read_adv_tx_power_sync`: legacy only (mixing with extended
/// advertising commands is forbidden).
#[must_use]
pub const fn le_read_adv_tx_power(i: &ControllerInfo) -> bool {
    i.commands.has(25, 0x40) && !i.le_features.ext_adv()
}

/// `hci_le_read_tx_power_sync`.
#[must_use]
pub const fn le_read_tx_power(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(38, 0x80) && !q.contains(Quirks::BROKEN_READ_TRANSMIT_POWER)
}

/// `hci_le_set_rpa_timeout_sync`.
#[must_use]
pub const fn le_set_rpa_timeout(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(35, 0x04) && !q.contains(Quirks::BROKEN_SET_RPA_TIMEOUT)
}

/// `hci_set_le_support_sync`: the Write LE Host Supported parameters
/// `(le, simul)`, when a BR/EDR controller's host LE bit must change.
#[must_use]
pub const fn le_host_supported(i: &ControllerInfo, h: &Host) -> Option<(u8, u8)> {
    if !i.features.bredr() {
        return None;
    }
    let le = h.le as u8;
    if le == i.features.host_le() as u8 {
        None
    } else {
        Some((le, 0))
    }
}

/// `hci_set_event_mask_page_2_sync`: the page-2 mask, only when it would
/// change something (some Broadcom controllers advertise but reject it).
#[must_use]
pub fn event_mask_page2(i: &ControllerInfo) -> Option<[u8; 8]> {
    if !i.commands.has(22, 0x04) {
        return None;
    }
    let f = &i.features;
    let mut e = [0u8; 8];
    let mut changed = false;
    if f.cpb_central() {
        e[1] |= 0x40 | 0x80;
        e[2] |= 0x08 | 0x20;
        changed = true;
    }
    if f.cpb_peripheral() {
        e[2] |= 0x01 | 0x02 | 0x04 | 0x10;
        changed = true;
    }
    if f.ping() || i.le_features.has(le::PING) {
        e[2] |= 0x80;
        changed = true;
    }
    changed.then_some(e)
}

/// `mws_transport_config_capable`.
#[must_use]
pub const fn mws_transport_config(i: &ControllerInfo, q: Quirks) -> bool {
    i.commands.has(30, 0x08) && !q.contains(Quirks::BROKEN_MWS_TRANSPORT_CONFIG)
}

/// `hci_write_sc_support_1_sync`.
#[must_use]
pub const fn write_sc_support(i: &ControllerInfo, h: &Host) -> bool {
    h.ssp && i.features.sc() && h.sc
}

/// `hci_le_set_default_phy_sync`: `(all_phys, tx_phys, rx_phys)` when the
/// command is supported.
#[must_use]
pub const fn default_phy(i: &ControllerInfo, q: Quirks) -> Option<(u8, u8, u8)> {
    if !i.commands.has(35, 0x20) {
        return None;
    }
    let mut p = 0x01; // HCI_LE_SET_PHY_1M
    if i.le_features.has(le::PHY_2M) {
        p |= 0x02;
    }
    if i.le_features.has(le::PHY_CODED) && !q.contains(Quirks::BROKEN_LE_CODED) {
        p |= 0x04;
    }
    Some((0x00, p, p))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::info::VER_4_0;
    use proptest::prelude::*;

    fn info(ver: u8, f0: [u8; 8], cmds: &[(usize, u8)], lf: [u8; 8]) -> ControllerInfo {
        let mut i = ControllerInfo::NEW;
        i.version.hci_ver = ver;
        i.features.pages[0] = f0;
        for &(o, m) in cmds {
            i.commands.0[o] |= m;
        }
        i.le_features.0 = lf;
        i
    }

    #[test]
    fn event_mask_bredr_and_le_only() {
        // A BR/EDR 2.1 controller with SSP, EIR, RSSI inquiry, LE.
        let i = info(
            6,
            [0xff, 0xff, 0x8f, 0xfe, 0x5b, 0xff, 0x59, 0x83],
            &[],
            [0; 8],
        );
        let e = event_mask(&i, Quirks::NONE, &Host::LINUX).unwrap();
        assert_eq!(e, [0xff, 0xff, 0xfb, 0xff, 0x07, 0xf8, 0xbf, 0x3d]);
        // LE-only: a different default.
        let mut i = info(
            9,
            [0; 8],
            &[(0, 0x20), (2, 0x80)],
            [0x01, 0, 0, 0, 0, 0, 0, 0],
        );
        i.features.pages[0][4] = 0x60;
        let e = event_mask(&i, Quirks::NONE, &Host::LINUX).unwrap();
        assert_eq!(e, [0x90, 0xe8, 0x04, 0x02, 0, 0x80, 0, 0x20]);
        // Bluetooth 1.1: no mask at all.
        assert_eq!(
            event_mask(&info(1, [0; 8], &[], [0; 8]), Quirks::NONE, &Host::LINUX),
            None
        );
    }

    #[test]
    fn small_decisions() {
        let i = info(VER_4_0, [0; 8], &[], [0; 8]);
        assert!(read_local_commands(&i, Quirks::NONE));
        assert!(!read_local_commands(&i, Quirks::BROKEN_LOCAL_COMMANDS));
        assert!(!read_local_commands(
            &info(1, [0; 8], &[], [0; 8]),
            Quirks::NONE
        ));
        assert_eq!(inquiry_mode(&i, Quirks::NONE), None);
        assert_eq!(inquiry_mode(&i, Quirks::FIXUP_INQUIRY_MODE), Some(1));
        let mut j = i.clone();
        j.features.pages[0][6] = 0x01;
        assert_eq!(inquiry_mode(&j, Quirks::FIXUP_INQUIRY_MODE), Some(2));
        assert_eq!(auth_enable(&Host::LINUX, false), None);
        assert_eq!(
            auth_enable(
                &Host {
                    link_security: true,
                    ..Host::LINUX
                },
                false
            ),
            Some(1)
        );
        assert_eq!(link_policy(&i), None);
        let k = info(
            VER_4_0,
            [0xe0, 0x01, 0, 0, 0, 0, 0, 0],
            &[(5, 0x10)],
            [0; 8],
        );
        assert_eq!(link_policy(&k), Some(0x0f));
        assert_eq!(
            default_phy(
                &info(9, [0; 8], &[(35, 0x20)], [0, 0x09, 0, 0, 0, 0, 0, 0]),
                Quirks::BROKEN_LE_CODED
            ),
            Some((0, 3, 3))
        );
        let mut m = i.clone();
        m.features.pages[0][7] = 0x80;
        m.features.max_page = 7;
        assert_eq!(ext_feature_pages(&m), 2..3);
        m.features.max_page = 1;
        assert_eq!(ext_feature_pages(&m), 2..2);
        let p2 = info(9, [0; 8], &[(22, 0x04)], [0x10, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(event_mask_page2(&p2), Some([0, 0, 0x80, 0, 0, 0, 0, 0]));
        assert_eq!(
            event_mask_page2(&info(9, [0; 8], &[(22, 0x04)], [0; 8])),
            None
        );
    }

    proptest! {
        /// The masks only set bits Linux's functions can set, and the
        /// page-1 mask keeps Command Complete/Status and Hardware Error
        /// (the events the host cannot run without).
        #[test]
        fn masks_keep_essentials(ver in 2u8..14, f0 in any::<[u8; 8]>(), c in any::<[u8; 8]>(), lf in any::<[u8; 8]>(), q in any::<u64>(), susp in any::<bool>()) {
            let mut i = info(ver, f0, &[], lf);
            for (k, b) in c.iter().enumerate() { i.commands.0[k * 5 % 64] = *b; }
            let h = Host { suspended: susp, ..Host::LINUX };
            let e = event_mask(&i, Quirks(q), &h).unwrap();
            prop_assert_eq!(e[1] & 0xe0, 0xe0);
            let l = le_event_mask(&i, Quirks(q));
            prop_assert_eq!(l[7], 0);
            prop_assert_eq!(l[6] & !0x07, 0);
            let r = ext_feature_pages(&i);
            prop_assert!(r.start == 2 && r.end <= 3);
        }
    }
}
