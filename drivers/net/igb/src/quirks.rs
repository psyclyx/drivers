//! Device identity and quirk tables: Linux `igb_pci_tbl` (`igb_main.c`),
//! `igb_get_invariants_82575()` (`e1000_82575.c`), `enum e1000_mac_type`
//! (`e1000_hw.h`) and the `IGB_FLAG_*` bits (`igb.h`), as data.
//!
//! A PCI id selects a [`MacType`] and a media type; together they give a
//! [`BoardInfo`]: RAR count, queue counts, the MSI-X scheme and the flag
//! set. The adjustments Linux makes from registers (`CTRL_EXT.LINK_MODE`
//! for SGMII/serdes, `STATUS.FUNC` for the port, `FWSM.MODE` for
//! manageability) are applied by [`BoardInfo::refine`] once the controller
//! can read them.

use hw::{PciId, PciKey, flags};

use crate::regs::{CtrlExt, Status};

flags! {
    /// Capability and run-time flags, bit-compatible with Linux
    /// `adapter->flags` (`IGB_FLAG_*`).
    pub struct Quirks(u32) {
        /// MSI is available.
        HAS_MSI = 0, "IGB_FLAG_HAS_MSI";
        /// Direct cache access enabled (run time).
        DCA_ENABLED = 1, "IGB_FLAG_DCA_ENABLED";
        /// First port of a quad-port adapter.
        QUAD_PORT_A = 2, "IGB_FLAG_QUAD_PORT_A";
        /// One MSI-X vector serves an Rx and a Tx queue (run time).
        QUEUE_PAIRS = 3, "IGB_FLAG_QUEUE_PAIRS";
        /// DMA coalescing supported.
        DMAC = 4, "IGB_FLAG_DMAC";
        /// Hash UDP/IPv4 for RSS (ethtool).
        RSS_FIELD_IPV4_UDP = 6, "IGB_FLAG_RSS_FIELD_IPV4_UDP";
        /// Hash UDP/IPv6 for RSS (ethtool).
        RSS_FIELD_IPV6_UDP = 7, "IGB_FLAG_RSS_FIELD_IPV6_UDP";
        /// Wake on LAN supported.
        WOL_SUPPORTED = 8, "IGB_FLAG_WOL_SUPPORTED";
        /// I210 link workaround: delay reporting link up by a second.
        NEED_LINK_UPDATE = 9, "IGB_FLAG_NEED_LINK_UPDATE";
        /// Media changed, re-run `get_invariants` on reset.
        MEDIA_RESET = 10, "IGB_FLAG_MEDIA_RESET";
        /// Media auto sense capable (82580/I350 with copper + SFP).
        MAS_CAPABLE = 11, "IGB_FLAG_MAS_CAPABLE";
        /// Media auto sense enabled (NVM).
        MAS_ENABLE = 12, "IGB_FLAG_MAS_ENABLE";
        /// MSI-X in use.
        HAS_MSIX = 13, "IGB_FLAG_HAS_MSIX";
        /// Energy Efficient Ethernet (I350+).
        EEE = 14, "IGB_FLAG_EEE";
        /// VLAN promiscuous mode active (run time).
        VLAN_PROMISC = 15, "IGB_FLAG_VLAN_PROMISC";
        /// Legacy (non-build_skb) Rx buffers.
        RX_LEGACY = 16, "IGB_FLAG_RX_LEGACY";
        /// I210 Qav transmit mode.
        FQTSS = 17, "IGB_FLAG_FQTSS";
    }
}

/// `enum e1000_mac_type`, the members igb drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MacType {
    /// 82575EB/GB.
    I82575,
    /// 82576 (what QEMU's `-device igb` emulates).
    I82576,
    /// 82580 and DH89xxCC.
    I82580,
    /// I350.
    I350,
    /// I354 (Avoton SoC).
    I354,
    /// I210.
    I210,
    /// I211.
    I211,
}

impl MacType {
    /// Linux compares `mac->type >= e1000_82580` and so on; the enum order
    /// here is the Linux order.
    #[must_use]
    pub const fn at_least(self, other: Self) -> bool {
        self as u8 >= other as u8
    }
    /// `mac->rar_entry_count` (`igb_init_mac_params_82575()`).
    #[must_use]
    pub const fn rar_entries(self) -> usize {
        match self {
            Self::I82576 | Self::I82580 => 24,
            Self::I350 | Self::I354 => 32,
            Self::I82575 | Self::I210 | Self::I211 => 16,
        }
    }
    /// `igb_get_max_rss_queues()` without VFs.
    #[must_use]
    pub const fn max_rss_queues(self) -> u8 {
        match self {
            Self::I211 => 2,
            Self::I82575 | Self::I210 => 4,
            _ => 8,
        }
    }
    /// `IGB_MAX_TX_QUEUES` as the register map allows per MAC: 4 on
    /// 82575, 16 on 82576 (half for VFs), 8 otherwise, 4 on I210/I211.
    #[must_use]
    pub const fn max_queues(self) -> u8 {
        match self {
            Self::I82575 | Self::I210 => 4,
            Self::I211 => 2,
            Self::I82576 => 16,
            Self::I82580 | Self::I350 | Self::I354 => 8,
        }
    }
    /// MSI-X vectors the MAC provides (`IGB_MAX_MSIX`-like per part):
    /// 10 on 82575, 25 on 82576/82580/I350/I354, 5 on I210/I211.
    #[must_use]
    pub const fn msix_vectors(self) -> u8 {
        match self {
            Self::I82575 => 10,
            Self::I82576 | Self::I82580 | Self::I350 | Self::I354 => 25,
            Self::I210 | Self::I211 => 5,
        }
    }
    /// `mac->uta_reg_count`.
    #[must_use]
    pub const fn uta_reg_count(self) -> usize {
        match self {
            Self::I82575 => 0,
            _ => crate::regs::UTA_REG_COUNT,
        }
    }
    /// Does this part have an SR-IOV mailbox (`igb_init_mbx_params_pf`)?
    #[must_use]
    pub const fn has_mailbox(self) -> bool {
        matches!(self, Self::I82576 | Self::I350)
    }
    /// 82575 needs a unique context index per Tx ring
    /// (`IGB_RING_FLAG_TX_CTX_IDX`).
    #[must_use]
    pub const fn tx_ctx_idx(self) -> bool {
        matches!(self, Self::I82575)
    }
    /// 82576 reports a false SCTP checksum error on 60-byte frames
    /// (`IGB_RING_FLAG_RX_SCTP_CSUM`).
    #[must_use]
    pub const fn rx_sctp_csum_quirk(self) -> bool {
        matches!(self, Self::I82576)
    }
    /// The MSI-X vector allocation scheme (`igb_assign_vector()`).
    #[must_use]
    pub const fn ivar_scheme(self) -> IvarScheme {
        match self {
            Self::I82575 => IvarScheme::Msixbm,
            Self::I82576 => IvarScheme::ColumnMajor,
            _ => IvarScheme::RowMajor,
        }
    }
}

/// How queue interrupts map to MSI-X vectors (`igb_assign_vector()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IvarScheme {
    /// 82575: `MSIXBM(vector)` holds an `EICR` bitmask.
    Msixbm,
    /// 82576: `IVAR` bytes ordered column-major (row = queue & 7, column
    /// = queue & 8).
    ColumnMajor,
    /// 82580+: row-major (row = queue >> 1, column = queue & 1).
    RowMajor,
}

/// Physical medium (`enum e1000_media_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MediaType {
    /// Twisted pair through the internal PHY.
    Copper,
    /// Internal SerDes (fiber, backplane, 1000BASE-KX).
    InternalSerdes,
    /// Not identified.
    Unknown,
}

/// What the PCI id says before registers are read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardInfo {
    /// The MAC.
    pub mac: MacType,
    /// Default medium from the device id (fiber/serdes/backplane ids are
    /// serdes; `refine` consults `CTRL_EXT.LINK_MODE`).
    pub media: MediaType,
    /// Flags.
    pub quirks: Quirks,
    /// PCI function (`hw->bus.func`), from `STATUS.FUNC` after `refine`.
    pub func: u8,
    /// SGMII link mode is active (`dev_spec->sgmii_active`).
    pub sgmii_active: bool,
    /// Manageability firmware present (`mac->arc_subsystem_valid`).
    pub arc_subsystem_valid: bool,
    /// I210/I211 with no flash: iNVM (`!igb_get_flash_presence_i210()`),
    /// from the device id (`*_FLASHLESS`) until `EECD` is read.
    pub flashless: bool,
}

impl BoardInfo {
    /// `igb_get_invariants_82575()` + `igb_init_mac_params_82575()`
    /// register-driven refinements: medium from `CTRL_EXT.LINK_MODE`,
    /// port from `STATUS.FUNC`, manageability from `FWSM.MODE`.
    #[must_use]
    pub fn refine(mut self, ctrl_ext: CtrlExt, status: Status, fwsm_mode: u32) -> Self {
        self.media = MediaType::Copper;
        self.sgmii_active = false;
        match ctrl_ext.get(CtrlExt::LINK_MODE) {
            CtrlExt::LINK_MODE_1000BASE_KX => self.media = MediaType::InternalSerdes,
            CtrlExt::LINK_MODE_SGMII => {
                // igb_sgmii_uses_mdio_82575() needs MDIC/MDICNFG; without an
                // SFP EEPROM reader we take Linux's fallback: SGMII copper.
                self.media = MediaType::Copper;
                self.sgmii_active = true;
            }
            CtrlExt::LINK_MODE_PCIE_SERDES => {
                // igb_set_sfp_media_type_82575() reads the SFP EEPROM over
                // I2C; the fallback when nothing is identified is serdes.
                self.media = MediaType::InternalSerdes;
            }
            _ => {}
        }
        self.func = status.get(Status::FUNC) as u8;
        self.arc_subsystem_valid = fwsm_mode != 0;
        self
    }

    /// `igb_acquire_phy_82575()`'s `SW_FW_SYNC` mask for this port.
    #[must_use]
    pub const fn phy_swfw_mask(&self) -> u16 {
        use crate::regs::swfw;
        match self.func {
            1 => swfw::PHY1_SM,
            2 => swfw::PHY2_SM,
            3 => swfw::PHY3_SM,
            _ => swfw::PHY0_SM,
        }
    }
}

/// `PCI_VENDOR_ID_INTEL`.
pub use hw::pci::vendor::INTEL as VENDOR_INTEL;

/// Device ids of `igb_pci_tbl` (`e1000_hw.h`).
#[allow(missing_docs)]
pub mod dev_id {
    pub const I82575EB_COPPER: u16 = 0x10A7;
    pub const I82575EB_FIBER_SERDES: u16 = 0x10A9;
    pub const I82575GB_QUAD_COPPER: u16 = 0x10D6;
    pub const I82576: u16 = 0x10C9;
    pub const I82576_FIBER: u16 = 0x10E6;
    pub const I82576_SERDES: u16 = 0x10E7;
    pub const I82576_QUAD_COPPER: u16 = 0x10E8;
    pub const I82576_QUAD_COPPER_ET2: u16 = 0x1526;
    pub const I82576_NS: u16 = 0x150A;
    pub const I82576_NS_SERDES: u16 = 0x1518;
    pub const I82576_SERDES_QUAD: u16 = 0x150D;
    pub const I82580_COPPER: u16 = 0x150E;
    pub const I82580_FIBER: u16 = 0x150F;
    pub const I82580_SERDES: u16 = 0x1510;
    pub const I82580_SGMII: u16 = 0x1511;
    pub const I82580_COPPER_DUAL: u16 = 0x1516;
    pub const I82580_QUAD_FIBER: u16 = 0x1527;
    pub const DH89XXCC_SGMII: u16 = 0x0438;
    pub const DH89XXCC_SERDES: u16 = 0x043A;
    pub const DH89XXCC_BACKPLANE: u16 = 0x043C;
    pub const DH89XXCC_SFP: u16 = 0x0440;
    pub const I350_COPPER: u16 = 0x1521;
    pub const I350_FIBER: u16 = 0x1522;
    pub const I350_SERDES: u16 = 0x1523;
    pub const I350_SGMII: u16 = 0x1524;
    pub const I354_BACKPLANE_1GBPS: u16 = 0x1F40;
    pub const I354_SGMII: u16 = 0x1F41;
    pub const I354_BACKPLANE_2_5GBPS: u16 = 0x1F45;
    pub const I210_COPPER: u16 = 0x1533;
    pub const I210_FIBER: u16 = 0x1536;
    pub const I210_SERDES: u16 = 0x1537;
    pub const I210_SGMII: u16 = 0x1538;
    pub const I210_COPPER_FLASHLESS: u16 = 0x157B;
    pub const I210_SERDES_FLASHLESS: u16 = 0x157C;
    pub const I211_COPPER: u16 = 0x1539;
}

/// One row of `igb_pci_tbl` with what `igb_get_invariants_82575()`
/// derives from the id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciRow {
    /// Device id.
    pub device: u16,
    /// MAC.
    pub mac: MacType,
    /// Medium from the id.
    pub media: MediaType,
    /// I210 flashless SKU.
    pub flashless: bool,
}

const fn row(device: u16, mac: MacType, media: MediaType) -> PciRow {
    PciRow {
        device,
        mac,
        media,
        flashless: false,
    }
}

/// `igb_pci_tbl`, in Linux order (35 rows).
pub const PCI_ID_TABLE: &[PciRow] = {
    use MacType::{I210, I211, I350, I354, I82575 as M82575, I82576 as M82576, I82580 as M82580};
    use MediaType::{Copper, InternalSerdes};
    #[allow(clippy::wildcard_imports)] // the table is every id in the module
    use dev_id::*;
    &[
        row(I354_BACKPLANE_1GBPS, I354, InternalSerdes),
        row(I354_SGMII, I354, Copper),
        row(I354_BACKPLANE_2_5GBPS, I354, InternalSerdes),
        row(I211_COPPER, I211, Copper),
        row(I210_COPPER, I210, Copper),
        row(I210_FIBER, I210, InternalSerdes),
        row(I210_SERDES, I210, InternalSerdes),
        row(I210_SGMII, I210, Copper),
        PciRow {
            device: I210_COPPER_FLASHLESS,
            mac: I210,
            media: Copper,
            flashless: true,
        },
        PciRow {
            device: I210_SERDES_FLASHLESS,
            mac: I210,
            media: InternalSerdes,
            flashless: true,
        },
        row(I350_COPPER, I350, Copper),
        row(I350_FIBER, I350, InternalSerdes),
        row(I350_SERDES, I350, InternalSerdes),
        row(I350_SGMII, I350, Copper),
        row(I82580_COPPER, M82580, Copper),
        row(I82580_FIBER, M82580, InternalSerdes),
        row(I82580_QUAD_FIBER, M82580, InternalSerdes),
        row(I82580_SERDES, M82580, InternalSerdes),
        row(I82580_SGMII, M82580, Copper),
        row(I82580_COPPER_DUAL, M82580, Copper),
        row(DH89XXCC_SGMII, M82580, Copper),
        row(DH89XXCC_SERDES, M82580, InternalSerdes),
        row(DH89XXCC_BACKPLANE, M82580, InternalSerdes),
        row(DH89XXCC_SFP, M82580, InternalSerdes),
        row(I82576, M82576, Copper),
        row(I82576_NS, M82576, Copper),
        row(I82576_NS_SERDES, M82576, InternalSerdes),
        row(I82576_FIBER, M82576, InternalSerdes),
        row(I82576_SERDES, M82576, InternalSerdes),
        row(I82576_SERDES_QUAD, M82576, InternalSerdes),
        row(I82576_QUAD_COPPER_ET2, M82576, Copper),
        row(I82576_QUAD_COPPER, M82576, Copper),
        row(I82575EB_COPPER, M82575, Copper),
        row(I82575EB_FIBER_SERDES, M82575, InternalSerdes),
        row(I82575GB_QUAD_COPPER, M82575, Copper),
    ]
};

/// The table row for a PCI id, if igb drives it.
#[must_use]
pub fn pci_row(id: PciId) -> Option<&'static PciRow> {
    if id.vendor != VENDOR_INTEL {
        return None;
    }
    PCI_ID_TABLE.iter().find(|r| r.device == id.device)
}

/// `igb_probe()`'s view of a device before any register is read:
/// `igb_get_invariants_82575()`'s id switch plus the flags `igb_sw_init()`
/// sets unconditionally (`HAS_MSIX`, `WOL_SUPPORTED`, DMAC on 82580+).
#[must_use]
pub fn board_for(key: PciKey) -> Option<BoardInfo> {
    let r = pci_row(key.id)?;
    let mut q = Quirks::HAS_MSIX;
    if matches!(
        r.device,
        dev_id::I82575GB_QUAD_COPPER
            | dev_id::I82576_QUAD_COPPER
            | dev_id::I82576_QUAD_COPPER_ET2
            | dev_id::I82580_QUAD_FIBER
    ) {
        q = q.with(Quirks::QUAD_PORT_A);
    }
    if r.mac.at_least(MacType::I82580) && !matches!(r.mac, MacType::I210 | MacType::I211) {
        q = q.with(Quirks::DMAC);
    }
    if r.mac.at_least(MacType::I350) {
        q = q.with(Quirks::EEE);
    }
    Some(BoardInfo {
        mac: r.mac,
        media: r.media,
        quirks: q,
        func: 0,
        sgmii_active: false,
        arc_subsystem_valid: false,
        flashless: r.flashless,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_has_every_linux_row() {
        assert_eq!(PCI_ID_TABLE.len(), 35);
        let qemu = board_for(PciKey::new(PciId::new(VENDOR_INTEL, dev_id::I82576))).unwrap();
        assert_eq!(qemu.mac, MacType::I82576);
        assert_eq!(qemu.media, MediaType::Copper);
        assert!(qemu.quirks.contains(Quirks::HAS_MSIX));
        assert!(!qemu.quirks.contains(Quirks::DMAC));
        assert_eq!(qemu.mac.rar_entries(), 24);
        assert_eq!(qemu.mac.ivar_scheme(), IvarScheme::ColumnMajor);
        let i210 = board_for(PciKey::new(PciId::new(
            VENDOR_INTEL,
            dev_id::I210_COPPER_FLASHLESS,
        )))
        .unwrap();
        assert!(i210.flashless);
        assert_eq!(i210.mac.rar_entries(), 16);
        assert_eq!(i210.mac.ivar_scheme(), IvarScheme::RowMajor);
        assert!(i210.quirks.contains(Quirks::EEE));
        let i350 = board_for(PciKey::new(PciId::new(VENDOR_INTEL, dev_id::I350_COPPER))).unwrap();
        assert!(i350.quirks.contains(Quirks::DMAC));
        assert!(i350.mac.has_mailbox());
        assert_eq!(i350.mac.rar_entries(), 32);
        assert!(board_for(PciKey::new(PciId::new(VENDOR_INTEL, 0x10D3))).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x1234, dev_id::I82576))).is_none());
        assert_eq!(Quirks::HAS_MSIX.0, 1 << 13);
        assert_eq!(Quirks::FQTSS.0, 1 << 17);
    }

    #[test]
    fn refine_reads_link_mode_and_function() {
        let b = board_for(PciKey::new(PciId::new(VENDOR_INTEL, dev_id::I82576))).unwrap();
        let r = b.refine(
            CtrlExt(0).with(CtrlExt::LINK_MODE, CtrlExt::LINK_MODE_PCIE_SERDES),
            Status(0).with(Status::FUNC, 1),
            0,
        );
        assert_eq!(r.media, MediaType::InternalSerdes);
        assert_eq!(r.func, 1);
        assert_eq!(r.phy_swfw_mask(), crate::regs::swfw::PHY1_SM);
        assert!(!r.arc_subsystem_valid);
        let r = b.refine(
            CtrlExt(0).with(CtrlExt::LINK_MODE, CtrlExt::LINK_MODE_SGMII),
            Status(0).with(Status::FUNC, 3),
            2,
        );
        assert!(r.sgmii_active);
        assert_eq!(r.media, MediaType::Copper);
        assert_eq!(r.phy_swfw_mask(), crate::regs::swfw::PHY3_SM);
        assert!(r.arc_subsystem_valid);
        assert!(MacType::I210.at_least(MacType::I82580));
        assert!(!MacType::I82576.at_least(MacType::I82580));
    }
}
