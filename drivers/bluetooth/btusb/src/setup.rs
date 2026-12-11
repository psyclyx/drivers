//! The vendor setup hooks `btusb_probe` installs that need no firmware:
//! `btusb_setup_csr` (detect the CSR clones that squat on 0a12:0001 and
//! quirk them) and `btusb_setup_bcm92035`. The firmware downloaders
//! (Intel, Broadcom patchram, Realtek, MediaTek, Qualcomm) are gaps: the
//! controller is brought up with whatever its ROM runs.
//!
//! A hook runs between [`Control::open`](bt_hci::Control::open)
//! and [`Control::init`](bt_hci::Control::init), as
//! `hdev->setup` runs in `hci_dev_setup_sync`.

use bt_hci::info::{VER_1_1, VER_1_2, VER_2_0, VER_2_1, VER_4_0};
use bt_hci::wire::rp::LocalVersion;
use bt_hci::{Control, Detected, Fault, Inbound, Link, Opcode, Packet, Quirks, Transport};
use hw::{Barrier, Diag, Sleep, log};

use crate::quirks::Setup;

/// `btusb_setup_csr`'s clone test on Read Local Version Information and
/// `bcdDevice`: a real CSR chip reports manufacturer 10 and an LMP
/// subversion equal to its HCI revision (both the firmware build), and its
/// build number bounds the Bluetooth version it can support.
#[must_use]
pub const fn csr_is_fake(v: &LocalVersion, bcd_device: u16) -> bool {
    if v.manufacturer != 10 || v.hci_rev != v.lmp_subver {
        return true;
    }
    let s = v.lmp_subver;
    if s <= 0x034e && v.hci_ver > VER_1_1 {
        return true;
    }
    if s <= 0x0529 && v.hci_ver > VER_1_2 {
        return true;
    }
    if s <= 0x0c5c && v.hci_ver > VER_2_0 {
        return true;
    }
    if s <= 0x1899 && v.hci_ver > VER_2_1 {
        return true;
    }
    if s <= 0x22bb && v.hci_ver > VER_4_0 {
        return true;
    }
    // "Other clones which beat all the above checks".
    bcd_device == 0x0134 && s == 0x0c5c && v.hci_ver == VER_2_0
}

/// What a CSR clone gets ("adding workarounds"): these set ...
pub const CSR_CLONE_SET: Quirks = Quirks(
    Quirks::BROKEN_STORED_LINK_KEY.0
        | Quirks::BROKEN_ERR_DATA_REPORTING.0
        | Quirks::BROKEN_FILTER_CLEAR_ALL.0
        | Quirks::NO_SUSPEND_NOTIFIER.0
        | Quirks::BROKEN_READ_VOICE_SETTING.0
        | Quirks::BROKEN_READ_PAGE_SCAN_TYPE.0,
);
/// ... and these are cleared ("not an actual early Bluetooth 1.1 device
/// from CSR").
pub const CSR_CLONE_CLEAR: Quirks =
    Quirks(Quirks::RESET_ON_CLOSE.0 | Quirks::SIMULTANEOUS_DISCOVERY.0);

/// What the CSR test found, as the [`Detected`] quirks it adds and removes
/// on top of the id table's.
#[must_use]
pub const fn csr_detected(fake: bool) -> Detected {
    if fake {
        Detected {
            set: CSR_CLONE_SET,
            clear: CSR_CLONE_CLEAR,
        }
    } else {
        Detected::NONE
    }
}

/// What a setup hook did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SetupOutcome {
    /// Nothing to do (the generic path).
    Generic,
    /// `btusb_setup_csr` ran; `true` if it found a clone.
    Csr(bool),
    /// `btusb_setup_bcm92035` ran (its failure is only logged, as in Linux).
    Bcm92035,
    /// The hook downloads firmware, which is not implemented: the
    /// controller runs its ROM.
    FirmwareSkipped(Setup),
}

/// Run `setup` on an open controller (`hdev->setup`), its commands sent
/// through `link`. What it finds is recorded with
/// [`Control::set_detected`]. Errors from the commands are returned,
/// except the BCM92035 vendor command's, which Linux only logs.
pub async fn run<H, X, F, const N: usize>(
    ctl: &mut Control,
    link: &mut Link<'_, X, F, N>,
    hal: &H,
    setup: Setup,
    bcd_device: u16,
) -> bt_hci::Result<SetupOutcome>
where
    H: Sleep + Barrier + Diag,
    X: Transport,
    F: FnMut(Packet<'_>, Inbound<'_>),
{
    let t = ctl.timeouts().init_cmd;
    match setup {
        Setup::None => Ok(SetupOutcome::Generic),
        Setup::Csr => {
            let r = ctl
                .command_bound(hal, link, Opcode::READ_LOCAL_VERSION, &[], t)
                .await?;
            let Some(v) = LocalVersion::parse(r.params) else {
                log!(hal, Error, "CSR: Local version length mismatch");
                return Err(Fault::Malformed {
                    opcode: Opcode::READ_LOCAL_VERSION,
                }
                .into());
            };
            if v.status != 0 {
                return Err(bt_hci::error::status(Opcode::READ_LOCAL_VERSION, v.status));
            }
            log!(
                hal,
                Info,
                "CSR: Setting up dongle with HCI ver={} rev={:04x}",
                v.hci_ver,
                v.hci_rev
            );
            let fake = csr_is_fake(&v, bcd_device);
            if fake {
                log!(
                    hal,
                    Warn,
                    "CSR: Unbranded CSR clone detected; adding workarounds"
                );
                ctl.set_detected(csr_detected(true))?;
            }
            Ok(SetupOutcome::Csr(fake))
        }
        Setup::Bcm92035 => {
            let r = ctl
                .command_bound(hal, link, Opcode(0xfc3b), &[0x00], t)
                .await
                .map(drop);
            // linux: btusb_setup_bcm92035() only logs a failed command.
            if let Err(e) = r {
                log!(hal, Error, "BCM92035 command failed ({e})");
            }
            Ok(SetupOutcome::Bcm92035)
        }
        other => {
            log!(
                hal,
                Warn,
                "{other:?} firmware setup not implemented; using the controller's ROM"
            );
            Ok(SetupOutcome::FirmwareSkipped(other))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn v(hci_ver: u8, rev: u16, manufacturer: u16, sub: u16) -> LocalVersion {
        LocalVersion {
            status: 0,
            hci_ver,
            hci_rev: rev,
            lmp_ver: hci_ver,
            manufacturer,
            lmp_subver: sub,
        }
    }

    #[test]
    fn csr_builds() {
        // Legit builds from btusb_setup_csr's table.
        for (ver, b) in [
            (1, 0x0073),
            (1, 0x034e),
            (2, 0x04d9),
            (3, 0x0c5c),
            (4, 0x1899),
            (6, 0x22bb),
        ] {
            assert!(!csr_is_fake(&v(ver, b, 10, b), 0x0100), "{ver} {b:#x}");
        }
        // A Barrot 8041a02 (HCI rev 0x0810, subversion 0x1012).
        assert!(csr_is_fake(&v(6, 0x0810, 10, 0x1012), 0x0134));
        // Build 0x073 claiming 4.0.
        assert!(csr_is_fake(&v(6, 0x0073, 10, 0x0073), 0x0100));
        // Not CSR at all.
        assert!(csr_is_fake(&v(4, 0x1899, 2, 0x1899), 0x0100));
        // The 0x0134 clone that passes the rest.
        assert!(csr_is_fake(&v(3, 0x0c5c, 10, 0x0c5c), 0x0134));
        let q = csr_detected(true).apply(Quirks::RESET_ON_CLOSE | Quirks::SIMULTANEOUS_DISCOVERY);
        assert!(q.contains(CSR_CLONE_SET) && !q.intersects(CSR_CLONE_CLEAR));
    }

    proptest! {
        /// Anything that does not identify as CSR with matching build
        /// numbers is a clone; a clone loses the 1.1-era quirks.
        #[test]
        fn csr_rules(ver in any::<u8>(), rev in any::<u16>(), m in any::<u16>(), sub in any::<u16>(), bcd in any::<u16>(), q in any::<u64>()) {
            let x = v(ver, rev, m, sub);
            if m != 10 || rev != sub { prop_assert!(csr_is_fake(&x, bcd)); }
            if ver <= 1 && m == 10 && rev == sub && bcd != 0x0134 { prop_assert!(!csr_is_fake(&x, bcd)); }
            let out = csr_detected(true).apply(Quirks(q));
            prop_assert_eq!(csr_detected(false).apply(Quirks(q)), Quirks(q));
            prop_assert!(!out.intersects(CSR_CLONE_CLEAR) && out.contains(CSR_CLONE_SET));
        }
    }
}
