//! Linux's quirk tables as data.
//!
//! * [`Quirks`]: host controller quirks, bit-compatible with Linux
//!   `enum ufshcd_quirks` (`include/ufs/ufshcd.h`).
//! * [`board_for`]: `ufshcd_pci_tbl[]` (`drivers/ufs/host/ufshcd-pci.c`),
//!   each row's variant ops reduced to what they decide: quirks, the NOP
//!   OUT timeout, where the MCQ doorbells live, the MAC override, and
//!   whether link startup first disables the host's TX LCC.
//! * [`DevQuirks`] and [`dev_quirks`]: `ufs_fixups[]` (`ufshcd.c`) keyed on
//!   `wManufacturerID` and the product name prefix.

use core::time::Duration;

pub use hw::{PciId, PciKey};

hw::flags! {
    /// Host controller quirks (bits 0–27 follow Linux, then private platform flags).
    pub struct Quirks(u32) {
        /// Interrupt aggregation is broken.
        BROKEN_INTR_AGGR = 0, "UFSHCD_QUIRK_BROKEN_INTR_AGGR";
        /// Wait 1 ms between DME commands.
        DELAY_BEFORE_DME_CMDS = 1, "UFSHCD_QUIRK_DELAY_BEFORE_DME_CMDS";
        /// Line control commands are broken: disable the device's TX LCC
        /// after link startup.
        BROKEN_LCC = 2, "UFSHCD_QUIRK_BROKEN_LCC";
        /// `PA_RXHSUNTERMCAP` must be set before a power mode change.
        BROKEN_PA_RXHSUNTERMCAP = 3, "UFSHCD_QUIRK_BROKEN_PA_RXHSUNTERMCAP";
        /// Peer DME access needs an AUTO power mode.
        DME_PEER_ACCESS_AUTO_MODE = 4, "UFSHCD_QUIRK_DME_PEER_ACCESS_AUTO_MODE";
        /// `REG_UFS_VERSION` is wrong; the variant supplies the version.
        BROKEN_UFS_HCI_VERSION = 5, "UFSHCD_QUIRK_BROKEN_UFS_HCI_VERSION";
        /// `UTRLCLR`/`UTMRLCLR` take 1 to clear (inverted).
        BROKEN_REQ_LIST_CLR = 6, "UFSHCI_QUIRK_BROKEN_REQ_LIST_CLR";
        /// Do not reset interrupt aggregation after completions.
        SKIP_RESET_INTR_AGGR = 7, "UFSHCI_QUIRK_SKIP_RESET_INTR_AGGR";
        /// `HCE` is broken: enable with DME_RESET + DME_ENABLE instead.
        BROKEN_HCE = 8, "UFSHCI_QUIRK_BROKEN_HCE";
        /// PRDT offsets and lengths are in bytes, not dwords.
        PRDT_BYTE_GRAN = 9, "UFSHCD_QUIRK_PRDT_BYTE_GRAN";
        /// OCS FATAL ERROR is reported with a valid response: trust the
        /// response.
        BROKEN_OCS_FATAL_ERROR = 10, "UFSHCD_QUIRK_BROKEN_OCS_FATAL_ERROR";
        /// Auto-hibernate is broken.
        BROKEN_AUTO_HIBERN8 = 11, "UFSHCD_QUIRK_BROKEN_AUTO_HIBERN8";
        /// No manual WriteBooster flush control.
        SKIP_MANUAL_WB_FLUSH_CTRL = 12, "UFSHCI_QUIRK_SKIP_MANUAL_WB_FLUSH_CTRL";
        /// Do not program the default UniPro timeouts on power mode change.
        SKIP_DEF_UNIPRO_TIMEOUT_SETTING = 13, "UFSHCD_QUIRK_SKIP_DEF_UNIPRO_TIMEOUT_SETTING";
        /// UIC commands are not supported: pretend they succeed.
        BROKEN_UIC_CMD = 15, "UFSHCD_QUIRK_BROKEN_UIC_CMD";
        /// Skip the PHY configuration after link startup.
        SKIP_PH_CONFIGURATION = 16, "UFSHCD_QUIRK_SKIP_PH_CONFIGURATION";
        /// Hibernate only in FASTAUTO.
        HIBERN_FASTAUTO = 18, "UFSHCD_QUIRK_HIBERN_FASTAUTO";
        /// Re-initialise after the first max gear switch.
        REINIT_AFTER_MAX_GEAR_SWITCH = 19, "UFSHCD_QUIRK_REINIT_AFTER_MAX_GEAR_SWITCH";
        /// MCQ CQ event interrupts are broken.
        MCQ_BROKEN_INTR = 20, "UFSHCD_QUIRK_MCQ_BROKEN_INTR";
        /// MCQ SQ run-time commands are broken.
        MCQ_BROKEN_RTC = 21, "UFSHCD_QUIRK_MCQ_BROKEN_RTC";
        /// Custom crypto profile.
        CUSTOM_CRYPTO_PROFILE = 22, "UFSHCD_QUIRK_CUSTOM_CRYPTO_PROFILE";
        /// `CRYPTO_GENERAL_ENABLE` is broken.
        BROKEN_CRYPTO_ENABLE = 23, "UFSHCD_QUIRK_BROKEN_CRYPTO_ENABLE";
        /// Crypto keys go in the PRDT.
        KEYS_IN_PRDT = 24, "UFSHCD_QUIRK_KEYS_IN_PRDT";
        /// `CAP.LSDBS` is wrong: legacy doorbell mode is available.
        BROKEN_LSDBS_CAP = 25, "UFSHCD_QUIRK_BROKEN_LSDBS_CAP";
        /// Issue DME_LINK_STARTUP only once.
        PERFORM_LINK_STARTUP_ONCE = 26, "UFSHCD_QUIRK_PERFORM_LINK_STARTUP_ONCE";
        /// VCC needs a delay after power on.
        VCC_ON_DELAY = 27, "UFSHCD_QUIRK_VCC_ON_DELAY";
        /// Per-tag nexus bitmaps and 4 KiB DMA segment limit.
        EXYNOS = 28, "EXYNOS";
        /// KDN inline encryption with extended PRDT descriptors.
        FMP_PRDT = 29, "FMP_PRDT";
    }
}

/// Where a board's MCQ operation and runtime registers are (the
/// `op_runtime_config` variant op).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum McqOpr {
    /// The board has no MCQ support in Linux: legacy doorbell only.
    None,
    /// Read the four offsets from queue 0's `SQDAO`/`SQISAO`/`CQDAO`/
    /// `CQISAO` and step by `stride` per queue (`ufs_qemu_op_runtime_config()`:
    /// stride 48).
    FromConfig {
        /// Bytes between consecutive queues' blocks.
        stride: u32,
    },
    /// Fixed offsets (`ufs_intel_op_runtime_config()`).
    Fixed {
        /// SQ doorbell block of queue 0.
        sqd: u32,
        /// SQ interrupt status block of queue 0.
        sqis: u32,
        /// CQ doorbell block of queue 0.
        cqd: u32,
        /// CQ interrupt status block of queue 0.
        cqis: u32,
        /// Bytes between consecutive queues' blocks.
        stride: u32,
    },
}

/// One `ufshcd_pci_tbl[]` row's behaviour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Board {
    /// The variant ops name (`"qemu-pci"`, `"intel-pci"`, or `"generic"`).
    pub name: &'static str,
    /// Quirks the variant's `init` sets.
    pub quirks: Quirks,
    /// `hba->nop_out_timeout` (`NOP_OUT_TIMEOUT` 50 ms unless the variant
    /// raises it).
    pub nop_out_timeout: Duration,
    /// MCQ operation and runtime register layout.
    pub mcq: McqOpr,
    /// `get_hba_mac` override (`ufs_qemu_get_hba_mac()`: `MAX_SUPP_MAC`).
    pub mac: Option<u32>,
    /// `ufs_intel_link_startup_notify(PRE_CHANGE)`: disable the host's TX
    /// LCC if `PA_LOCAL_TX_LCC_ENABLE` reads nonzero.
    pub disable_host_lcc: bool,
    /// `UFSHCD_CAP_WB_EN`.
    pub write_booster: bool,
}

impl Board {
    /// A controller with no variant ops (Samsung, AMD rows; also what a
    /// non-PCI caller starts from).
    pub const GENERIC: Self = Self {
        name: "generic",
        quirks: Quirks::NONE,
        nop_out_timeout: NOP_OUT_TIMEOUT,
        mcq: McqOpr::None,
        mac: None,
        disable_host_lcc: false,
        write_booster: false,
    };
}

/// `NOP_OUT_TIMEOUT`.
pub const NOP_OUT_TIMEOUT: Duration = Duration::from_millis(50);
/// `MAX_SUPP_MAC` (`ufshcd-pci.c`).
pub const MAX_SUPP_MAC: u32 = 64;

/// PCI vendor ids (`pci_ids.h`).
pub use hw::pci::vendor;

/// QEMU's `-device ufs`.
pub const QEMU_UFS: PciId = PciId::new(vendor::REDHAT, 0x0013);

const QEMU: Board = Board {
    name: "qemu-pci",
    mcq: McqOpr::FromConfig { stride: 48 },
    mac: Some(MAX_SUPP_MAC),
    ..Board::GENERIC
};

const INTEL_CNL: Board = Board {
    name: "intel-pci",
    disable_host_lcc: true,
    ..Board::GENERIC
};

/// `ufs_intel_ehl_init()`.
const INTEL_EHL: Board = Board {
    quirks: Quirks::BROKEN_AUTO_HIBERN8,
    ..INTEL_CNL
};

/// `ufs_intel_lkf_init()`.
const INTEL_LKF: Board = Board {
    quirks: Quirks::BROKEN_AUTO_HIBERN8,
    nop_out_timeout: Duration::from_millis(200),
    ..INTEL_CNL
};

/// `ufs_intel_adl_init()`.
const INTEL_ADL: Board = Board {
    quirks: Quirks::BROKEN_AUTO_HIBERN8.with(Quirks::PERFORM_LINK_STARTUP_ONCE),
    nop_out_timeout: Duration::from_millis(200),
    write_booster: true,
    ..INTEL_CNL
};

/// `ufs_intel_mtl_init()` + `ufs_intel_op_runtime_config()`.
const INTEL_MTL: Board = Board {
    mcq: McqOpr::Fixed {
        sqd: 0x2800,
        sqis: 0x2814,
        cqd: 0x281C,
        cqis: 0x2824,
        stride: 0x30,
    },
    write_booster: true,
    ..INTEL_CNL
};

/// `ufshcd_pci_tbl[]`, in Linux's order.
pub const UFSHCD_PCI_TBL: &[(PciId, Board)] = &[
    (QEMU_UFS, QEMU),
    (PciId::new(vendor::SAMSUNG, 0xC00C), Board::GENERIC),
    (PciId::new(vendor::INTEL, 0x9DFA), INTEL_CNL),
    (PciId::new(vendor::INTEL, 0x4B41), INTEL_EHL),
    (PciId::new(vendor::INTEL, 0x4B43), INTEL_EHL),
    (PciId::new(vendor::INTEL, 0x98FA), INTEL_LKF),
    (PciId::new(vendor::INTEL, 0x51FF), INTEL_ADL),
    (PciId::new(vendor::INTEL, 0x54FF), INTEL_ADL),
    (PciId::new(vendor::INTEL, 0x7E47), INTEL_MTL),
    (PciId::new(vendor::INTEL, 0xA847), INTEL_MTL),
    (PciId::new(vendor::INTEL, 0x7747), INTEL_MTL),
    (PciId::new(vendor::INTEL, 0xE447), INTEL_MTL),
    (PciId::new(vendor::INTEL, 0x4D47), INTEL_MTL),
    (PciId::new(vendor::INTEL, 0xD335), INTEL_MTL),
    (PciId::new(vendor::AMD, 0x1B29), Board::GENERIC),
];

/// The board `ufshcd-pci` binds `key` to (its table is keyed on the id
/// alone), or `None` if it would not bind.
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    UFSHCD_PCI_TBL
        .iter()
        .find(|(i, _)| *i == key.id)
        .map(|(_, b)| *b)
}

hw::flags! {
    /// Device quirks (`UFS_DEVICE_QUIRK_*`, `include/ufs/ufs_quirks.h`).
    pub struct DevQuirks(u32) {
        /// Recover from DL NAC errors with a NOP instead of a reset.
        RECOVERY_FROM_DL_NAC_ERRORS = 2, "UFS_DEVICE_QUIRK_RECOVERY_FROM_DL_NAC_ERRORS";
        /// Raise `PA_TACTIVATE`.
        PA_TACTIVATE = 4, "UFS_DEVICE_QUIRK_PA_TACTIVATE";
        /// Delay before entering a low-power mode.
        DELAY_BEFORE_LPM = 6, "UFS_DEVICE_QUIRK_DELAY_BEFORE_LPM";
        /// Tune the host's `PA_TACTIVATE`.
        HOST_PA_TACTIVATE = 7, "UFS_DEVICE_QUIRK_HOST_PA_TACTIVATE";
        /// Tune the host's `PA_SaveConfigTime`.
        HOST_PA_SAVECONFIGTIME = 8, "UFS_DEVICE_QUIRK_HOST_PA_SAVECONFIGTIME";
        /// Tune the host's `VS_DebugSaveConfigTime`.
        HOST_VS_DEBUGSAVECONFIGTIME = 9, "UFS_DEVICE_QUIRK_HOST_VS_DEBUGSAVECONFIGTIME";
        /// Extended features (WriteBooster) on a pre-3.1 device.
        SUPPORT_EXTENDED_FEATURES = 10, "UFS_DEVICE_QUIRK_SUPPORT_EXTENDED_FEATURES";
        /// Override `PA_HIBERN8TIME`.
        PA_HIBER8TIME = 12, "UFS_DEVICE_QUIRK_PA_HIBER8TIME";
        /// No `qTimestamp` attribute despite UFS 4.0.
        NO_TIMESTAMP_SUPPORT = 13, "UFS_DEVICE_QUIRK_NO_TIMESTAMP_SUPPORT";
        /// Lengthen the device's HS-G1 synchronisation (Qualcomm hosts).
        PA_TX_HSG1_SYNC_LENGTH = 16, "UFS_DEVICE_QUIRK_PA_TX_HSG1_SYNC_LENGTH";
        /// Tune the host's transmitter de-emphasis (Qualcomm hosts).
        PA_TX_DEEMPHASIS_TUNING = 17, "UFS_DEVICE_QUIRK_PA_TX_DEEMPHASIS_TUNING";
    }
}

/// UFS device vendor ids (`UFS_VENDOR_*`).
pub mod ufs_vendor {
    /// `UFS_VENDOR_MICRON`.
    pub const MICRON: u16 = 0x12C;
    /// `UFS_VENDOR_SAMSUNG`.
    pub const SAMSUNG: u16 = 0x1CE;
    /// `UFS_VENDOR_SKHYNIX`.
    pub const SKHYNIX: u16 = 0x1AD;
    /// `UFS_VENDOR_TOSHIBA`.
    pub const TOSHIBA: u16 = 0x198;
    /// `UFS_VENDOR_WDC`.
    pub const WDC: u16 = 0x145;
    /// `UFS_ANY_VENDOR`.
    pub const ANY: u16 = 0xFFFF;
}

/// `UFS_ANY_MODEL`.
pub const ANY_MODEL: &[u8] = b"ANY_MODEL";

/// `ufs_fixups[]`: `(wManufacturerID, model prefix, quirks)`.
pub const UFS_FIXUPS: &[(u16, &[u8], DevQuirks)] = &[
    (ufs_vendor::MICRON, ANY_MODEL, DevQuirks::DELAY_BEFORE_LPM),
    (
        ufs_vendor::SAMSUNG,
        ANY_MODEL,
        DevQuirks::DELAY_BEFORE_LPM
            .with(DevQuirks::HOST_PA_TACTIVATE)
            .with(DevQuirks::PA_HIBER8TIME)
            .with(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS),
    ),
    (
        ufs_vendor::SKHYNIX,
        ANY_MODEL,
        DevQuirks::HOST_PA_SAVECONFIGTIME,
    ),
    (
        ufs_vendor::SKHYNIX,
        b"hB8aL1",
        DevQuirks::HOST_VS_DEBUGSAVECONFIGTIME,
    ),
    (ufs_vendor::TOSHIBA, ANY_MODEL, DevQuirks::DELAY_BEFORE_LPM),
    (
        ufs_vendor::TOSHIBA,
        b"THGLF2G9C8KBADG",
        DevQuirks::PA_TACTIVATE,
    ),
    (
        ufs_vendor::TOSHIBA,
        b"THGLF2G9D8KBADG",
        DevQuirks::PA_TACTIVATE,
    ),
    (
        ufs_vendor::TOSHIBA,
        b"THGJFJT0E25BAIP",
        DevQuirks::NO_TIMESTAMP_SUPPORT,
    ),
    (
        ufs_vendor::TOSHIBA,
        b"THGJFJT1E45BATP",
        DevQuirks::NO_TIMESTAMP_SUPPORT,
    ),
];

/// `ufshcd_fixup_dev_quirks()` over [`UFS_FIXUPS`]: every row whose vendor
/// matches (or is `UFS_ANY_VENDOR`) and whose model is a prefix of `model`
/// (`STR_PRFX_EQUAL`) or `UFS_ANY_MODEL` contributes its quirks.
#[must_use]
pub fn dev_quirks(manufacturer_id: u16, model: &[u8]) -> DevQuirks {
    let mut q = DevQuirks::NONE;
    for (vid, m, f) in UFS_FIXUPS {
        let vendor_ok = *vid == manufacturer_id || *vid == ufs_vendor::ANY;
        let model_ok = *m == ANY_MODEL || model.starts_with(m);
        if vendor_ok && model_ok {
            q |= *f;
        }
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_rows() {
        assert_eq!(UFSHCD_PCI_TBL.len(), 15);
        assert_eq!(board_for(PciKey::new(QEMU_UFS)).unwrap().name, "qemu-pci");
        assert_eq!(board_for(PciKey::new(QEMU_UFS)).unwrap().mac, Some(64));
        let adl = board_for(PciKey::new(PciId::new(vendor::INTEL, 0x51FF))).unwrap();
        assert!(adl.quirks.contains(Quirks::PERFORM_LINK_STARTUP_ONCE));
        assert_eq!(adl.nop_out_timeout, Duration::from_millis(200));
        assert!(matches!(
            board_for(PciKey::new(PciId::new(vendor::INTEL, 0xD335)))
                .unwrap()
                .mcq,
            McqOpr::Fixed { sqd: 0x2800, .. }
        ));
        assert_eq!(
            board_for(PciKey::new(PciId::new(vendor::AMD, 0x1B29))),
            Some(Board::GENERIC)
        );
        assert_eq!(
            board_for(PciKey::new(PciId::new(vendor::INTEL, 0x0001))),
            None
        );
        assert_eq!(Quirks::BROKEN_LSDBS_CAP.0, 1 << 25);
    }

    #[test]
    fn fixups() {
        assert_eq!(
            dev_quirks(ufs_vendor::TOSHIBA, b"THGLF2G9C8KBADG-XYZ"),
            DevQuirks::DELAY_BEFORE_LPM | DevQuirks::PA_TACTIVATE
        );
        assert_eq!(
            dev_quirks(ufs_vendor::TOSHIBA, b"OTHER"),
            DevQuirks::DELAY_BEFORE_LPM
        );
        assert!(
            dev_quirks(ufs_vendor::SAMSUNG, b"x").contains(DevQuirks::RECOVERY_FROM_DL_NAC_ERRORS)
        );
        assert_eq!(dev_quirks(ufs_vendor::WDC, b"x"), DevQuirks::NONE);
        assert_eq!(
            dev_quirks(ufs_vendor::SKHYNIX, b"hB8aL1"),
            DevQuirks::HOST_PA_SAVECONFIGTIME | DevQuirks::HOST_VS_DEBUGSAVECONFIGTIME
        );
    }
}
