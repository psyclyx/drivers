//! `igc_pci_tbl`, the per-device behaviour Linux spells as `if`s on the
//! device id, and the capability flags, as data (Linux `igc_main.c`
//! `igc_pci_tbl`, `igc_probe()`, `igc_sw_init()`; `igc_base.c`
//! `igc_get_invariants_base()`, `igc_is_device_id_i225()`,
//! `igc_is_device_id_i226()`; `igc_ptp.c` `igc_is_crosststamp_supported()`;
//! `igc.h` `IGC_FLAG_*`).
//!
//! Every id maps to one board (`board_base`) and one MAC (`igc_i225`); what
//! differs is which family an id belongs to, and that is what the I225 and
//! I226 errata key on.

use hw::pci::vendor::INTEL;
use hw::{PciKey, flags};

/// `IGC_DEV_ID_*` (`igc_hw.h`).
pub mod dev_id {
    /// I225-LM.
    pub const I225_LM: u16 = 0x15F2;
    /// I225-V.
    pub const I225_V: u16 = 0x15F3;
    /// I225-I.
    pub const I225_I: u16 = 0x15F8;
    /// I220-V.
    pub const I220_V: u16 = 0x15F7;
    /// I225-K.
    pub const I225_K: u16 = 0x3100;
    /// I225-K2.
    pub const I225_K2: u16 = 0x3101;
    /// I226-K.
    pub const I226_K: u16 = 0x3102;
    /// I225-LMvP.
    pub const I225_LMVP: u16 = 0x5502;
    /// I226-LMvP.
    pub const I226_LMVP: u16 = 0x5503;
    /// I225-IT.
    pub const I225_IT: u16 = 0x0D9F;
    /// I226-LM.
    pub const I226_LM: u16 = 0x125B;
    /// I226-V.
    pub const I226_V: u16 = 0x125C;
    /// I226-IT.
    pub const I226_IT: u16 = 0x125D;
    /// I221-V.
    pub const I221_V: u16 = 0x125E;
    /// I226 with a blank NVM.
    pub const I226_BLANK_NVM: u16 = 0x125F;
    /// I225 with a blank NVM.
    pub const I225_BLANK_NVM: u16 = 0x15FD;
}

/// `igc_pci_tbl`: every id Linux binds, in Linux's order. All map to
/// `board_base`.
pub const PCI_ID_TABLE: [u16; 16] = {
    #[allow(clippy::wildcard_imports)]
    use dev_id::*;
    [
        I225_LM,
        I225_V,
        I225_I,
        I220_V,
        I225_K,
        I225_K2,
        I226_K,
        I225_LMVP,
        I226_LMVP,
        I225_IT,
        I226_LM,
        I226_V,
        I226_IT,
        I221_V,
        I226_BLANK_NVM,
        I225_BLANK_NVM,
    ]
};

flags! {
    /// Capability and per-device flags. Bits 0..24 are Linux's
    /// `adapter->flags` (`IGC_FLAG_*`) bit for bit; bits 24.. are this
    /// crate's names for the per-id behaviour Linux writes as an `if` on
    /// `hw->device_id` (the "linux name" says where).
    pub struct Quirks(u32) {
        /// MSI is available.
        HAS_MSI = 0, "IGC_FLAG_HAS_MSI";
        /// One vector serves an Rx and a Tx queue (run time).
        QUEUE_PAIRS = 3, "IGC_FLAG_QUEUE_PAIRS";
        /// DMA coalescing.
        DMAC = 4, "IGC_FLAG_DMAC";
        /// Hash UDP/IPv4 for RSS (ethtool).
        RSS_FIELD_IPV4_UDP = 6, "IGC_FLAG_RSS_FIELD_IPV4_UDP";
        /// Hash UDP/IPv6 for RSS (ethtool).
        RSS_FIELD_IPV6_UDP = 7, "IGC_FLAG_RSS_FIELD_IPV6_UDP";
        /// Wake on LAN supported (shares bit 8 with `IGC_FLAG_PTP` in Linux).
        WOL_SUPPORTED = 8, "IGC_FLAG_WOL_SUPPORTED";
        /// Debounce link-up after a link change (run time).
        NEED_LINK_UPDATE = 9, "IGC_FLAG_NEED_LINK_UPDATE";
        /// MSI-X is available (`igc_sw_init()` assumes it).
        HAS_MSIX = 13, "IGC_FLAG_HAS_MSIX";
        /// EEE was changed by the user (run time).
        EEE = 14, "IGC_FLAG_EEE";
        /// An I225 (`igc_is_device_id_i225()`).
        I225 = 24, "igc_is_device_id_i225()";
        /// An I226 (`igc_is_device_id_i226()`).
        I226 = 25, "igc_is_device_id_i226()";
        /// "Disable ASPM L1.2 on I226 devices to avoid packet loss"
        /// (`igc_probe()`: `pci_disable_link_state(pdev, PCIE_LINK_STATE_L1_2)`).
        DISABLE_ASPM_L1_2 = 26, "igc_probe(): igc_is_device_id_i226()";
        /// PCIe PTM cross-timestamping "could cause lockups when bringing
        /// the interface up/down" on I225-V (`igc_is_crosststamp_supported()`).
        NO_PTM_CROSSTSTAMP = 27, "igc_is_crosststamp_supported(): IGC_DEV_ID_I225_V";
        /// The NVM is blank (the `*_BLANK_NVM` ids); the MAC address is
        /// probably invalid and has to come from the platform.
        BLANK_NVM = 28, "IGC_DEV_ID_I22x_BLANK_NVM";
    }
}

/// Which silicon an id is (`igc_is_device_id_i225()`/`_i226()`; the I220-V,
/// I221-V and blank-NVM parts are neither).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// I225-LM/V/I/K/K2/LMvP/IT.
    I225,
    /// I226-LM/V/K/IT.
    I226,
    /// I220-V, I221-V, the blank-NVM ids: `igc_i225` with no per-family
    /// quirk.
    Other,
}

/// What `igc_probe()` knows about a device before reading a register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardInfo {
    /// The device id.
    pub device: u16,
    /// Its family.
    pub family: Family,
    /// Flags (`IGC_FLAG_HAS_MSIX | IGC_FLAG_WOL_SUPPORTED` from
    /// `igc_sw_init()`/`igc_probe()`, plus the per-id ones).
    pub quirks: Quirks,
}

/// The family of an id.
#[must_use]
pub const fn family(device: u16) -> Family {
    match device {
        dev_id::I225_LM
        | dev_id::I225_V
        | dev_id::I225_I
        | dev_id::I225_K
        | dev_id::I225_K2
        | dev_id::I225_LMVP
        | dev_id::I225_IT => Family::I225,
        dev_id::I226_LM | dev_id::I226_V | dev_id::I226_K | dev_id::I226_IT => Family::I226,
        _ => Family::Other,
    }
}

/// The per-id flags for a device in `igc_pci_tbl` (`None` otherwise).
#[must_use]
pub fn quirks_for(key: PciKey) -> Option<Quirks> {
    board_for(key).map(|b| b.quirks)
}

/// `igc_pci_tbl` → board, with the flags `igc_sw_init()` and `igc_probe()`
/// set unconditionally (`HAS_MSIX`, `WOL_SUPPORTED`) and the per-id ones.
#[must_use]
pub fn board_for(key: PciKey) -> Option<BoardInfo> {
    let id = key.id;
    if id.vendor != INTEL || !PCI_ID_TABLE.contains(&id.device) {
        return None;
    }
    let family = family(id.device);
    let mut q = Quirks::HAS_MSIX.with(Quirks::WOL_SUPPORTED);
    match family {
        Family::I225 => q = q.with(Quirks::I225),
        Family::I226 => q = q.with(Quirks::I226).with(Quirks::DISABLE_ASPM_L1_2),
        Family::Other => {}
    }
    if id.device == dev_id::I225_V {
        q = q.with(Quirks::NO_PTM_CROSSTSTAMP);
    }
    if matches!(id.device, dev_id::I225_BLANK_NVM | dev_id::I226_BLANK_NVM) {
        q = q.with(Quirks::BLANK_NVM);
    }
    Some(BoardInfo {
        device: id.device,
        family,
        quirks: q,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    #[test]
    fn table_matches_igc_pci_tbl() {
        assert_eq!(PCI_ID_TABLE.len(), 16);
        let n225 = PCI_ID_TABLE
            .iter()
            .filter(|d| family(**d) == Family::I225)
            .count();
        let n226 = PCI_ID_TABLE
            .iter()
            .filter(|d| family(**d) == Family::I226)
            .count();
        assert_eq!((n225, n226), (7, 4));
        let v = board_for(PciKey::new(PciId::new(INTEL, dev_id::I225_V))).unwrap();
        assert!(v.quirks.contains(Quirks::NO_PTM_CROSSTSTAMP | Quirks::I225));
        assert!(!v.quirks.contains(Quirks::DISABLE_ASPM_L1_2));
        let i226 = board_for(PciKey::new(PciId::new(INTEL, dev_id::I226_V))).unwrap();
        assert!(i226.quirks.contains(Quirks::DISABLE_ASPM_L1_2));
        assert!(!i226.quirks.contains(Quirks::NO_PTM_CROSSTSTAMP));
        let blank = board_for(PciKey::new(PciId::new(INTEL, dev_id::I226_BLANK_NVM))).unwrap();
        assert_eq!(blank.family, Family::Other);
        assert!(blank.quirks.contains(Quirks::BLANK_NVM | Quirks::HAS_MSIX));
        assert!(board_for(PciKey::new(PciId::new(INTEL, 0x10C9))).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x1234, dev_id::I225_V))).is_none());
        assert_eq!(
            quirks_for(PciKey::new(PciId::new(INTEL, dev_id::I221_V))),
            Some(Quirks::HAS_MSIX | Quirks::WOL_SUPPORTED)
        );
    }
}
