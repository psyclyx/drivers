//! What Linux knows about each ME generation: `mei_me_pci_tbl`
//! (`pci-me.c`) keyed on [`PciKey`], and the `struct mei_cfg` rows of
//! `hw-me.c` (`mei_me_*_cfg`) as [`Board`] values, resolved once at
//! attach.
//!
//! A `mei_cfg` carries function pointers (`quirk_probe`, `get_kind`);
//! here they are data: [`Probe`] says which firmware SKU excludes the
//! device, [`Kind`] what the head is, and both are evaluated by pure
//! functions over the firmware status registers.

use hw::pci::{PciKey, vendor};

use crate::regs::cfg::{
    PCI_CFG_HFS_1, PCI_CFG_HFS_2, PCI_CFG_HFS_3, PCI_CFG_HFS_4, PCI_CFG_HFS_5, PCI_CFG_HFS_6,
};
use crate::wire::fw_status::{Hfs1, Hfs2, Hfs3};

/// `quirk_probe`: the firmware SKUs a board's device must not be driven
/// with (their PCI function 0 reports them).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Probe {
    /// No exclusion.
    None,
    /// `mei_me_fw_type_nm()`: Node Manager firmware (`HFS_2` NM set, DM clear).
    Nm,
    /// `mei_me_fw_type_sps_4()`: SPS <= 4.0 (`HFS_1` operation mode 0xf).
    Sps4,
    /// `mei_me_fw_type_sps_ign()`: SPS or ignition firmware (`HFS_3` SKU).
    SpsIgn,
}

impl Probe {
    /// `mei_me_quirk_probe()`: does the firmware status of PCI function 0
    /// (`HFS_1`, `HFS_2`, `HFS_3`) exclude the device?
    #[must_use]
    pub const fn excludes(self, hfs1: u32, hfs2: u32, hfs3: u32) -> bool {
        match self {
            Self::None => false,
            Self::Nm => Hfs2(hfs2).is_nm(),
            Self::Sps4 => Hfs1(hfs1).is_sps_4(),
            Self::SpsIgn => Hfs3(hfs3).is_sps_or_ign(),
        }
    }
}

/// `enum mei_dev_kind` as `get_kind` decides it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// `MEI_DEV_KIND_MEI`.
    Mei,
    /// `MEI_DEV_KIND_ITOUCH`.
    Itouch,
    /// `mei_cfg_kind_ioe()`: `MEI_DEV_KIND_IOE` when function 0's `HFS_3`
    /// says so, else `MEI_DEV_KIND_MEI`.
    MeiOrIoe,
}

impl Kind {
    /// The `mei_dev_kind` name for `hfs3` (function 0's `HFS_3`).
    #[must_use]
    pub const fn name(self, hfs3: u32) -> &'static str {
        match self {
            Self::Itouch => "itouch",
            Self::MeiOrIoe if Hfs3(hfs3).is_ioe() => "ioe",
            Self::Mei | Self::MeiOrIoe => "mei",
        }
    }
}

/// `MEI_CFG_ICH_HFS`: no firmware status registers.
pub const ICH_HFS: &[u16] = &[];
/// `MEI_CFG_ICH10_HFS`.
pub const ICH10_HFS: &[u16] = &[PCI_CFG_HFS_1];
/// `MEI_CFG_PCH_HFS`.
pub const PCH_HFS: &[u16] = &[PCI_CFG_HFS_1, PCI_CFG_HFS_2];
/// `MEI_CFG_PCH8_HFS`.
pub const PCH8_HFS: &[u16] = &[
    PCI_CFG_HFS_1,
    PCI_CFG_HFS_2,
    PCI_CFG_HFS_3,
    PCI_CFG_HFS_4,
    PCI_CFG_HFS_5,
    PCI_CFG_HFS_6,
];

hw::flags! {
    /// The boolean members of `struct mei_cfg`, named after the `MEI_CFG_*`
    /// initialiser macros of `hw-me.c` that set them.
    pub struct Caps(u8) {
        /// `fw_ver_supported`: the MKHI firmware version query works.
        FW_VER = 0, "MEI_CFG_FW_VER_SUPP";
        /// `dma_size[]`: the board can run the 128 KiB DMA ring (not used here).
        DMA_128 = 1, "MEI_CFG_DMA_128";
        /// `hw_trc_supported`: `ME_TRC` is readable.
        TRC = 2, "MEI_CFG_TRC";
    }
}

/// One `struct mei_cfg` (`hw-me.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// Linux's `enum mei_cfg_idx` name.
    pub name: &'static str,
    /// `fw_status`: configuration offsets of the firmware status registers.
    pub fw_status: &'static [u16],
    /// `quirk_probe`.
    pub probe: Probe,
    /// `get_kind`.
    pub kind: Kind,
    /// The `MEI_CFG_*` capabilities.
    pub caps: Caps,
}

const fn board(name: &'static str, fw_status: &'static [u16], kind: Kind) -> Board {
    Board {
        name,
        fw_status,
        probe: Probe::None,
        kind,
        caps: Caps::FW_VER,
    }
}

impl Board {
    const fn probe(self, probe: Probe) -> Self {
        Self { probe, ..self }
    }
    const fn no_fw_ver(self) -> Self {
        Self {
            caps: self.caps.without(Caps::FW_VER),
            ..self
        }
    }
    const fn dma(self) -> Self {
        Self {
            caps: self.caps.with(Caps::DMA_128),
            ..self
        }
    }
    const fn trc(self) -> Self {
        Self {
            caps: self.caps.with(Caps::TRC),
            ..self
        }
    }

    /// `mei_me_ich_cfg`.
    pub const ICH: Self = board("MEI_ME_ICH_CFG", ICH_HFS, Kind::Mei).no_fw_ver();
    /// `mei_me_ich10_cfg`.
    pub const ICH10: Self = board("MEI_ME_ICH10_CFG", ICH10_HFS, Kind::Mei).no_fw_ver();
    /// `mei_me_pch6_cfg`.
    pub const PCH6: Self = board("MEI_ME_PCH6_CFG", PCH_HFS, Kind::Mei).no_fw_ver();
    /// `mei_me_pch7_cfg`.
    pub const PCH7: Self = board("MEI_ME_PCH7_CFG", PCH_HFS, Kind::Mei);
    /// `mei_me_pch_cpt_pbg_cfg`.
    pub const PCH_CPT_PBG: Self =
        board("MEI_ME_PCH_CPT_PBG_CFG", PCH_HFS, Kind::Mei).probe(Probe::Nm);
    /// `mei_me_pch8_cfg`.
    pub const PCH8: Self = board("MEI_ME_PCH8_CFG", PCH8_HFS, Kind::Mei);
    /// `mei_me_pch8_itouch_cfg`.
    pub const PCH8_ITOUCH: Self = board("MEI_ME_PCH8_ITOUCH_CFG", PCH8_HFS, Kind::Itouch);
    /// `mei_me_pch8_sps_4_cfg`.
    pub const PCH8_SPS_4: Self =
        board("MEI_ME_PCH8_SPS_4_CFG", PCH8_HFS, Kind::Mei).probe(Probe::Sps4);
    /// `mei_me_pch12_cfg`.
    pub const PCH12: Self = board("MEI_ME_PCH12_CFG", PCH8_HFS, Kind::Mei).dma();
    /// `mei_me_pch12_sps_4_cfg`.
    pub const PCH12_SPS_4: Self =
        board("MEI_ME_PCH12_SPS_4_CFG", PCH8_HFS, Kind::Mei).probe(Probe::Sps4);
    /// `mei_me_pch12_sps_cfg`.
    pub const PCH12_SPS: Self = board("MEI_ME_PCH12_SPS_CFG", PCH8_HFS, Kind::Mei)
        .dma()
        .probe(Probe::SpsIgn);
    /// `mei_me_pch12_itouch_sps_cfg`.
    pub const PCH12_SPS_ITOUCH: Self =
        board("MEI_ME_PCH12_SPS_ITOUCH_CFG", PCH8_HFS, Kind::Itouch).probe(Probe::SpsIgn);
    /// `mei_me_pch15_cfg`.
    pub const PCH15: Self = board("MEI_ME_PCH15_CFG", PCH8_HFS, Kind::Mei).dma().trc();
    /// `mei_me_pch15_sps_cfg`.
    pub const PCH15_SPS: Self = board("MEI_ME_PCH15_SPS_CFG", PCH8_HFS, Kind::Mei)
        .dma()
        .trc()
        .probe(Probe::SpsIgn);
    /// `mei_me_pch22_ioe_cfg`.
    pub const PCH22_IOE: Self = board("MEI_ME_PCH22_IOE_CFG", PCH8_HFS, Kind::MeiOrIoe)
        .dma()
        .trc();
}

/// `mei_me_pci_tbl` (`pci-me.c`): Intel device id → board, in Linux's order.
pub const PCI_TABLE: &[(u16, Board)] = &[
    (0x2974, Board::ICH),              // MEI_82946GZ
    (0x2984, Board::ICH),              // MEI_82G35
    (0x2994, Board::ICH),              // MEI_82Q965
    (0x29A4, Board::ICH),              // MEI_82G965
    (0x2A04, Board::ICH),              // MEI_82GM965
    (0x2A14, Board::ICH),              // MEI_82GME965
    (0x29B4, Board::ICH),              // MEI_ICH9_82Q35
    (0x29C4, Board::ICH),              // MEI_ICH9_82G33
    (0x29D4, Board::ICH),              // MEI_ICH9_82Q33
    (0x29E4, Board::ICH),              // MEI_ICH9_82X38
    (0x29F4, Board::ICH),              // MEI_ICH9_3200
    (0x28B4, Board::ICH),              // MEI_ICH9_6
    (0x28C4, Board::ICH),              // MEI_ICH9_7
    (0x28D4, Board::ICH),              // MEI_ICH9_8
    (0x28E4, Board::ICH),              // MEI_ICH9_9
    (0x28F4, Board::ICH),              // MEI_ICH9_10
    (0x2A44, Board::ICH),              // MEI_ICH9M_1
    (0x2A54, Board::ICH),              // MEI_ICH9M_2
    (0x2A64, Board::ICH),              // MEI_ICH9M_3
    (0x2A74, Board::ICH),              // MEI_ICH9M_4
    (0x2E04, Board::ICH10),            // MEI_ICH10_1
    (0x2E14, Board::ICH10),            // MEI_ICH10_2
    (0x2E24, Board::ICH10),            // MEI_ICH10_3
    (0x2E34, Board::ICH10),            // MEI_ICH10_4
    (0x3B64, Board::PCH6),             // MEI_IBXPK_1
    (0x3B65, Board::PCH6),             // MEI_IBXPK_2
    (0x1C3A, Board::PCH_CPT_PBG),      // MEI_CPT_1
    (0x1D3A, Board::PCH_CPT_PBG),      // MEI_PBG_1
    (0x1E3A, Board::PCH7),             // MEI_PPT_1
    (0x1CBA, Board::PCH7),             // MEI_PPT_2
    (0x1DBA, Board::PCH7),             // MEI_PPT_3
    (0x8C3A, Board::PCH8_SPS_4),       // MEI_LPT_H
    (0x8D3A, Board::PCH8_SPS_4),       // MEI_LPT_W
    (0x9C3A, Board::PCH8),             // MEI_LPT_LP
    (0x8CBA, Board::PCH8_SPS_4),       // MEI_LPT_HR
    (0x9CBA, Board::PCH8),             // MEI_WPT_LP
    (0x9CBB, Board::PCH8),             // MEI_WPT_LP_2
    (0x9D3A, Board::PCH8),             // MEI_SPT
    (0x9D3B, Board::PCH8),             // MEI_SPT_2
    (0x9D3E, Board::PCH8_ITOUCH),      // MEI_SPT_3
    (0xA13A, Board::PCH8_SPS_4),       // MEI_SPT_H
    (0xA13B, Board::PCH8_SPS_4),       // MEI_SPT_H_2
    (0xA1BA, Board::PCH12_SPS_4),      // MEI_LBG
    (0x1A9A, Board::PCH8),             // MEI_BXT_M
    (0x5A9A, Board::PCH8),             // MEI_APL_I
    (0x19E5, Board::PCH8),             // MEI_DNV_IE
    (0x319A, Board::PCH8),             // MEI_GLK
    (0xA2BA, Board::PCH8),             // MEI_KBP
    (0xA2BB, Board::PCH8),             // MEI_KBP_2
    (0xA2BE, Board::PCH8),             // MEI_KBP_3
    (0x9DE0, Board::PCH12),            // MEI_CNP_LP
    (0x9DE4, Board::PCH8_ITOUCH),      // MEI_CNP_LP_3
    (0xA360, Board::PCH12_SPS),        // MEI_CNP_H
    (0xA364, Board::PCH12_SPS_ITOUCH), // MEI_CNP_H_3
    (0x02E0, Board::PCH12),            // MEI_CMP_LP
    (0x02E4, Board::PCH8_ITOUCH),      // MEI_CMP_LP_3
    (0xA3BA, Board::PCH12),            // MEI_CMP_V
    (0x06E0, Board::PCH12),            // MEI_CMP_H
    (0x06E4, Board::PCH8_ITOUCH),      // MEI_CMP_H_3
    (0x34E0, Board::PCH12),            // MEI_ICP_LP
    (0x38E0, Board::PCH12),            // MEI_ICP_N
    (0xA0E0, Board::PCH15),            // MEI_TGP_LP
    (0x43E0, Board::PCH15_SPS),        // MEI_TGP_H
    (0x4DE0, Board::PCH15),            // MEI_JSP_N
    (0x4B70, Board::PCH15),            // MEI_MCC
    (0x4B75, Board::PCH8),             // MEI_MCC_4
    (0x18D3, Board::PCH8),             // MEI_CDF
    (0x1BE0, Board::PCH15_SPS),        // MEI_EBG
    (0x7AE8, Board::PCH15),            // MEI_ADP_S
    (0x7A60, Board::PCH15),            // MEI_ADP_LP
    (0x51E0, Board::PCH15),            // MEI_ADP_P
    (0x54E0, Board::PCH15),            // MEI_ADP_N
    (0x7A68, Board::PCH15_SPS),        // MEI_RPL_S
    (0x7E70, Board::PCH15),            // MEI_MTL_M
    (0x7F68, Board::PCH15),            // MEI_ARL_S
    (0x7770, Board::PCH15),            // MEI_ARL_H
    (0xA870, Board::PCH15),            // MEI_LNL_M
    (0xE370, Board::PCH15),            // MEI_PTL_H
    (0xE470, Board::PCH15),            // MEI_PTL_P
    (0x4D70, Board::PCH15),            // MEI_WCL_P
    (0x6E68, Board::PCH22_IOE),        // MEI_NVL_S
    (0xD370, Board::PCH15),            // MEI_NVL_H
];

/// `pci_match_id(mei_me_pci_tbl)`: the board Linux binds `key` with, if
/// any (`PCI_DEVICE_DATA`: any subsystem, any class).
#[must_use]
pub fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != vendor::INTEL {
        return None;
    }
    PCI_TABLE
        .iter()
        .find(|(id, _)| *id == key.id.device)
        .map(|&(_, b)| b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::pci::PciId;

    #[test]
    fn table_lookups() {
        let b = board_for(PciKey::new(PciId::new(vendor::INTEL, 0xA0E0))).unwrap();
        assert_eq!(b, Board::PCH15);
        assert!(
            b.caps.contains(Caps::TRC) && b.caps.contains(Caps::DMA_128) && b.fw_status.len() == 6
        );
        assert_eq!(
            board_for(PciKey::new(PciId::new(vendor::INTEL, 0x1234))),
            None
        );
        assert_eq!(board_for(PciKey::new(PciId::new(0x1022, 0xA0E0))), None);
        assert_eq!(PCI_TABLE.len(), 82);
        // Every id appears once.
        for (i, (a, _)) in PCI_TABLE.iter().enumerate() {
            assert!(PCI_TABLE[i + 1..].iter().all(|(b, _)| a != b), "{a:#x}");
        }
    }

    #[test]
    fn probe_quirks() {
        assert!(Probe::Nm.excludes(0, 0x200, 0));
        assert!(!Probe::Nm.excludes(0, 0x600, 0));
        assert!(Probe::Sps4.excludes(0xf_0000, 0, 0));
        assert!(Probe::SpsIgn.excludes(0, 0, 0x60));
        assert!(!Probe::SpsIgn.excludes(0, 0, 0x50));
        assert!(!Probe::None.excludes(!0, !0, !0));
        assert_eq!(Kind::MeiOrIoe.name(1), "ioe");
        assert_eq!(Kind::MeiOrIoe.name(0), "mei");
    }
}
