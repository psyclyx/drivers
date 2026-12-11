//! Linux's i8042 quirk flags and the shape of its DMI table
//! (`drivers/input/serio/i8042-acpipnpio.h`).
//!
//! The `i8042.*` module parameters and the per-machine `SERIO_QUIRK_*`
//! bits are one bit set: `i8042_pnp_init` ORs the DMI row's flags into
//! the module parameters. [`Quirks`] is that set with Linux's bit numbers.
//! The DMI strings that select a row are the caller's (this crate reads
//! no SMBIOS); [`dmi_quirks`] is the lookup over the handful of rows kept
//! here as illustration of the table's shape, not the full list.

use pure_hw::flags;

flags! {
    /// `SERIO_QUIRK_*` bits (`i8042-acpipnpio.h`) and the module parameters
    /// they set.
    pub struct Quirks(u32) {
        /// `i8042.nokbd`: do not probe or use the KBD port.
        NOKBD = 0, "SERIO_QUIRK_NOKBD";
        /// `i8042.noaux`: do not probe or use the AUX port.
        NOAUX = 1, "SERIO_QUIRK_NOAUX";
        /// `i8042.nomux`: do not check for active multiplexing.
        NOMUX = 2, "SERIO_QUIRK_NOMUX";
        /// Force multiplexing even where the default is off.
        FORCEMUX = 3, "SERIO_QUIRK_FORCEMUX";
        /// `i8042.unlock`: ignore the keyboard lock.
        UNLOCK = 4, "SERIO_QUIRK_UNLOCK";
        /// `i8042.probe_defer`: a failed CTR read is `-EPROBE_DEFER`.
        PROBE_DEFER = 5, "SERIO_QUIRK_PROBE_DEFER";
        /// `i8042.reset=1`: self-test the controller at probe and reset.
        RESET_ALWAYS = 6, "SERIO_QUIRK_RESET_ALWAYS";
        /// `i8042.reset=0`: never reset the controller.
        RESET_NEVER = 7, "SERIO_QUIRK_RESET_NEVER";
        /// `i8042.direct`: non-translated keyboard port.
        DIRECT = 8, "SERIO_QUIRK_DIRECT";
        /// `i8042.dumbkbd`: the controller can only read from the keyboard.
        DUMBKBD = 9, "SERIO_QUIRK_DUMBKBD";
        /// `i8042.noloop`: no AUX loopback while probing.
        NOLOOP = 10, "SERIO_QUIRK_NOLOOP";
        /// `i8042.notimeout`: ignore `I8042_STR_TIMEOUT`.
        NOTIMEOUT = 11, "SERIO_QUIRK_NOTIMEOUT";
        /// `i8042.kbdreset`: reset the keyboard while probing AUX.
        KBDRESET = 12, "SERIO_QUIRK_KBDRESET";
        /// `i8042.dritek`: enable the Dritek keyboard extension.
        DRITEK = 13, "SERIO_QUIRK_DRITEK";
        /// `i8042.nopnp`: do not use PNP for the controller's resources.
        NOPNP = 14, "SERIO_QUIRK_NOPNP";
        /// `i8042.forcenorestore`: do not restore CTR on resume.
        FORCENORESTORE = 15, "SERIO_QUIRK_FORCENORESTORE";
    }
}

/// `enum i8042_controller_reset_mode`: when `i8042_controller_reset`
/// runs the self test.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ResetMode {
    /// `I8042_RESET_NEVER`.
    Never,
    /// `I8042_RESET_ALWAYS`: also self-test at probe (`i8042_probe`).
    Always,
    /// `I8042_RESET_ON_S2RAM` (`I8042_RESET_DEFAULT`): only when resuming
    /// from suspend-to-RAM wants it.
    #[default]
    OnS2ram,
}

impl ResetMode {
    /// What the flags select (`SERIO_QUIRK_RESET_ALWAYS` / `RESET_NEVER`;
    /// both is `i8042_reset` as last set, Linux takes ALWAYS first).
    #[must_use]
    pub const fn from_quirks(q: Quirks) -> Self {
        if q.contains(Quirks::RESET_ALWAYS) {
            ResetMode::Always
        } else if q.contains(Quirks::RESET_NEVER) {
            ResetMode::Never
        } else {
            ResetMode::OnS2ram
        }
    }
    /// `i8042_controller_reset`'s decision to self-test.
    #[inline]
    #[must_use]
    pub const fn wants_selftest(self, s2r_wants_reset: bool) -> bool {
        match self {
            ResetMode::Always => true,
            ResetMode::Never => false,
            ResetMode::OnS2ram => s2r_wants_reset,
        }
    }
}

/// One row of `i8042_dmi_quirk_table[]`: the DMI strings (`sys_vendor`,
/// `product_name`, substrings as `DMI_MATCH` compares them) and the
/// flags. A `None` field matches anything.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmiQuirk {
    /// `DMI_SYS_VENDOR`.
    pub sys_vendor: Option<&'static str>,
    /// `DMI_PRODUCT_NAME` (or `DMI_BOARD_NAME` where Linux uses it).
    pub product: Option<&'static str>,
    /// `.driver_data`.
    pub flags: Quirks,
}

/// A few rows of `i8042_dmi_quirk_table[]`, illustrating the shape; the
/// table in Linux is several hundred entries long and keyed on DMI
/// strings this crate never reads.
pub const DMI_QUIRK_TABLE: &[DmiQuirk] = &[
    // ASUS G1S: "...resets the system when the touchpad is probed"
    DmiQuirk {
        sys_vendor: Some("ASUSTeK Computer Inc."),
        product: Some("G1S"),
        flags: Quirks::NOLOOP,
    },
    // Fujitsu Lifebook: multiplexing confuses the touchpad.
    DmiQuirk {
        sys_vendor: Some("FUJITSU SIEMENS"),
        product: Some("LIFEBOOK E4010"),
        flags: Quirks::NOMUX,
    },
    // Gigabyte with an Elantech touchpad: the keyboard needs a reset first.
    DmiQuirk {
        sys_vendor: Some("GIGABYTE"),
        product: Some("P34"),
        flags: Quirks::NOMUX.with(Quirks::KBDRESET),
    },
    // Lenovo ThinkPad L460: probe deferral.
    DmiQuirk {
        sys_vendor: Some("LENOVO"),
        product: Some("ThinkPad L460"),
        flags: Quirks::PROBE_DEFER,
    },
    // Clevo barebones.
    DmiQuirk {
        sys_vendor: Some("Clevo"),
        product: None,
        flags: Quirks::NOMUX
            .with(Quirks::RESET_ALWAYS)
            .with(Quirks::NOLOOP)
            .with(Quirks::NOPNP),
    },
];

/// `dmi_check_system(i8042_dmi_quirk_table)`: the flags of the first row
/// whose strings are substrings of the caller's `sys_vendor` and
/// `product` (`DMI_MATCH` is a substring match).
#[must_use]
pub fn dmi_quirks(sys_vendor: &str, product: &str) -> Quirks {
    DMI_QUIRK_TABLE
        .iter()
        .find(|r| {
            r.sys_vendor.is_none_or(|v| sys_vendor.contains(v))
                && r.product.is_none_or(|p| product.contains(p))
        })
        .map_or(Quirks::NONE, |r| r.flags)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_match_linux() {
        assert_eq!(Quirks::NOKBD.0, 1);
        assert_eq!(Quirks::NOLOOP.0, 1 << 10);
        assert_eq!(Quirks::FORCENORESTORE.0, 1 << 15);
        assert_eq!(Quirks::ALL.len(), 16);
        assert_eq!(ResetMode::from_quirks(Quirks::NONE), ResetMode::OnS2ram);
        assert_eq!(
            ResetMode::from_quirks(Quirks::RESET_NEVER),
            ResetMode::Never
        );
        assert_eq!(
            ResetMode::from_quirks(Quirks::RESET_ALWAYS | Quirks::RESET_NEVER),
            ResetMode::Always
        );
        assert!(ResetMode::OnS2ram.wants_selftest(true));
        assert!(!ResetMode::OnS2ram.wants_selftest(false));
        assert!(!ResetMode::Never.wants_selftest(true));
    }

    #[test]
    fn dmi_lookup_is_substring_first_match() {
        assert_eq!(dmi_quirks("ASUSTeK Computer Inc.", "G1S"), Quirks::NOLOOP);
        assert_eq!(dmi_quirks("Clevo", "anything"), DMI_QUIRK_TABLE[4].flags);
        assert_eq!(
            dmi_quirks("QEMU", "Standard PC (Q35 + ICH9, 2009)"),
            Quirks::NONE
        );
    }
}
