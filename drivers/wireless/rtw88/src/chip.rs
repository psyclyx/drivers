//! One row per chip (Linux `struct rtw_chip_info` in `rtw8822b.c`,
//! `rtw8822c.c`, `rtw8821c.c`, `rtw8723d.c`, `rtw8814a.c`, restricted to
//! what the PCIe transport reads), and the tables a row points at.
//!
//! Every place Linux's transport branches on `chip->id`, `wlan_cpu` or an
//! op pointer (`cfg_ldo25`, `efuse_grant`) is a field here; the code never
//! asks which chip it is driving.

use crate::pcie::IntfPhyPara;
use crate::power::PwrCmd;
use crate::seq;
use crate::wire::efuse::EfuseLayout;

/// `enum rtw_chip_type`, for the chips this crate binds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ChipId {
    /// RTL8822B (`RTW_CHIP_TYPE_8822B`).
    Rtl8822B,
    /// RTL8822C.
    Rtl8822C,
    /// RTL8821C.
    Rtl8821C,
    /// RTL8723D.
    Rtl8723D,
    /// RTL8814A.
    Rtl8814A,
}

/// `enum rtw_wlan_cpu`: which firmware CPU, and so which download path,
/// H2C queue and FIFO layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Wcpu {
    /// `RTW_WCPU_3081`: reserved-page + DDMA download, H2C queue, `HIMR3`.
    W3081,
    /// `RTW_WCPU_8051`: register-window download, no H2C queue.
    W8051,
}

/// `enum rtw_dma_mapping`: the priority queue a TX queue drains into.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DmaMapping {
    /// `RTW_DMA_MAPPING_EXTRA`.
    Extra = 0,
    /// `RTW_DMA_MAPPING_LOW`.
    Low = 1,
    /// `RTW_DMA_MAPPING_NORMAL`.
    Normal = 2,
    /// `RTW_DMA_MAPPING_HIGH`.
    High = 3,
}

/// `struct rtw_rqpn`: the PCIe row (`rqpn_table[1]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rqpn {
    /// `dma_map_vo`.
    pub vo: DmaMapping,
    /// `dma_map_vi`.
    pub vi: DmaMapping,
    /// `dma_map_be`.
    pub be: DmaMapping,
    /// `dma_map_bk`.
    pub bk: DmaMapping,
    /// `dma_map_mg`.
    pub mg: DmaMapping,
    /// `dma_map_hi`.
    pub hi: DmaMapping,
}

/// `struct rtw_page_table`: the PCIe row (`page_table[1]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PageTable {
    /// `hq_num`.
    pub hq: u16,
    /// `nq_num`.
    pub nq: u16,
    /// `lq_num`.
    pub lq: u16,
    /// `exq_num`.
    pub exq: u16,
    /// `gapq_num`.
    pub gapq: u16,
}

/// `struct rtw_prioq_addr`: a priority queue's reserved and available page counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrioqAddr {
    /// `rsvd`.
    pub rsvd: u16,
    /// `avail`.
    pub avail: u16,
}

/// `struct rtw_prioq_addrs`, indexed by [`DmaMapping`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrioqAddrs {
    /// `prio[]`.
    pub prio: [PrioqAddr; 4],
    /// `wsize`: the counters are 16-bit (else 8-bit).
    pub wsize: bool,
}

/// `chip->ops->cfg_ldo25`: where the 2.5 V e-fuse LDO enable bit is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ldo25 {
    /// The byte register.
    pub reg: u16,
    /// The enable bit.
    pub bit: u8,
}

/// What the transport needs to know about one chip.
#[allow(clippy::struct_excessive_bools)]
#[derive(Debug, PartialEq, Eq)]
pub struct ChipInfo {
    /// Which chip.
    pub id: ChipId,
    /// Marketing name of the PCIe part.
    pub name: &'static str,
    /// `fw_name`.
    pub fw_name: &'static str,
    /// `wlan_cpu`.
    pub wcpu: Wcpu,
    /// `tx_pkt_desc_sz`.
    pub tx_pkt_desc_sz: u8,
    /// `rx_pkt_desc_sz`.
    pub rx_pkt_desc_sz: u8,
    /// `phy_efuse_size`.
    pub phy_efuse_size: u16,
    /// `log_efuse_size`.
    pub log_efuse_size: u16,
    /// `ptct_efuse_size`.
    pub ptct_efuse_size: u16,
    /// `txff_size`.
    pub txff_size: u32,
    /// `rxff_size`.
    pub rxff_size: u32,
    /// `rsvd_drv_pg_num`.
    pub rsvd_drv_pg_num: u16,
    /// `page_size` (`TX_PAGE_SIZE`, 128).
    pub page_size: u16,
    /// `csi_buf_pg_num`.
    pub csi_buf_pg_num: u8,
    /// `sys_func_en`: the high byte of `REG_SYS_FUNC_EN` set at init.
    pub sys_func_en: u8,
    /// `pwr_on_seq`.
    pub pwr_on: &'static [&'static [PwrCmd]],
    /// `pwr_off_seq`.
    pub pwr_off: &'static [&'static [PwrCmd]],
    /// `rqpn_table[1]`.
    pub rqpn: Rqpn,
    /// `page_table[1]`.
    pub page_table: PageTable,
    /// `prioq_addrs`.
    pub prioq: PrioqAddrs,
    /// `intf_table->gen1_para`.
    pub intf_gen1: &'static [IntfPhyPara],
    /// `intf_table->gen2_para`.
    pub intf_gen2: &'static [IntfPhyPara],
    /// `ltecoex_addr != NULL`: the download saves and restores LTE coex register 0x38.
    pub ltecoex: bool,
    /// `hw_feature_report`.
    pub hw_feature_report: bool,
    /// `cfg_ldo25` (`None`: a no-op).
    pub ldo25: Option<Ldo25>,
    /// `efuse_grant` exists (RTL8723D, RTL8814A).
    pub efuse_grant: bool,
    /// The e-fuse layout.
    pub efuse: EfuseLayout,
    /// `lps_deep_mode_supported` (`BIT(LPS_DEEP_MODE_LCLK)` = 1, `_PG` = 2).
    pub lps_deep_mode: u8,
    /// 5 GHz capable (`band & RTW_BAND_5G`).
    pub band_5g: bool,
    /// `rtw_pwr_cmd_polling()`: RTL8723D clears `PFM_WOWL` first and sets it last.
    pub pfm_wowl_twice: bool,
    /// `rtw_pci_link_cfg()`: RTL8822C writes 0 to `RTK_PCIE_CLKDLY_CTRL`.
    pub pcie_clkdly_zero: bool,
    /// `rtw_pci_phy_cfg()`: RTL8821C disables the completion timeout.
    pub pcie_comp_timeout_dis: bool,
    /// `rtw_pci_interface_cfg()`: RTL8822C from this cut sets `PCIE_EMAC_PDN_AUX_TO_FAST_CLK`.
    pub pcie_aux_fast_clk_from_cut: Option<u8>,
    /// `rtw_pci_phy_cfg()`: RTL8822C with this RFE option sets `CF_L_V2`.
    pub cf_l_rfe: Option<u8>,
    /// `rtw_pci_suspend()`/`_resume()`: RTL8822C with this RFE option drives CLKREQ# low.
    pub clkreq_pad_low_rfe: Option<u8>,
    /// `rtw_pci_probe()`: RTL8821C behind an Intel bridge disables ASPM L1 while polling RX.
    pub rx_no_aspm_intel_bridge: bool,
    /// `rtw_download_firmware()`: RTL8821CE re-enables the BT device after every download.
    pub recover_bt_device: bool,
}

impl ChipInfo {
    /// Is this a 3081-CPU part (`rtw_chip_wcpu_3081()`)?
    #[inline]
    #[must_use]
    pub const fn is_3081(&self) -> bool {
        matches!(self.wcpu, Wcpu::W3081)
    }
}

const RQPN_COMMON: Rqpn = Rqpn {
    vo: DmaMapping::Normal,
    vi: DmaMapping::Normal,
    be: DmaMapping::Low,
    bk: DmaMapping::Low,
    mg: DmaMapping::Extra,
    hi: DmaMapping::High,
};

/// `prioq_addrs_8822b` and its 8822C/8821C/8814A twins (`REG_FIFOPAGE_INFO_*`, 16-bit).
const PRIOQ_V1: PrioqAddrs = PrioqAddrs {
    prio: [
        PrioqAddr {
            rsvd: 0x023c,
            avail: 0x023e,
        },
        PrioqAddr {
            rsvd: 0x0234,
            avail: 0x0236,
        },
        PrioqAddr {
            rsvd: 0x0238,
            avail: 0x023a,
        },
        PrioqAddr {
            rsvd: 0x0230,
            avail: 0x0232,
        },
    ],
    wsize: true,
};

/// `rtw8723x_common.prioq_addrs` (`REG_RQPN*`, 8-bit).
const PRIOQ_8723X: PrioqAddrs = PrioqAddrs {
    prio: [
        PrioqAddr {
            rsvd: 0x0216,
            avail: 0x0217,
        },
        PrioqAddr {
            rsvd: 0x0201,
            avail: 0x0205,
        },
        PrioqAddr {
            rsvd: 0x0214,
            avail: 0x0215,
        },
        PrioqAddr {
            rsvd: 0x0200,
            avail: 0x0204,
        },
    ],
    wsize: false,
};

const fn layout(mac_addr: u16) -> EfuseLayout {
    EfuseLayout {
        mac_addr,
        thermal: (0xba, None),
        pa_lna: true,
        xtal_mask: 0xff,
        rfe: true,
    }
}

/// `rtw8822b_hw_spec`.
pub const RTL8822B: ChipInfo = ChipInfo {
    id: ChipId::Rtl8822B,
    name: "RTL8822BE",
    fw_name: "rtw88/rtw8822b_fw.bin",
    wcpu: Wcpu::W3081,
    tx_pkt_desc_sz: 48,
    rx_pkt_desc_sz: 24,
    phy_efuse_size: 1024,
    log_efuse_size: 768,
    ptct_efuse_size: 96,
    txff_size: 262_144,
    rxff_size: 24576,
    rsvd_drv_pg_num: 8,
    page_size: 128,
    csi_buf_pg_num: 0,
    sys_func_en: 0xdc,
    pwr_on: seq::CARD_ENABLE_FLOW_8822B,
    pwr_off: seq::CARD_DISABLE_FLOW_8822B,
    rqpn: RQPN_COMMON,
    page_table: PageTable {
        hq: 64,
        nq: 64,
        lq: 64,
        exq: 64,
        gapq: 1,
    },
    prioq: PRIOQ_V1,
    intf_gen1: seq::PCIE_GEN1_PARAM_8822B,
    intf_gen2: seq::PCIE_GEN2_PARAM_8822B,
    ltecoex: true,
    hw_feature_report: true,
    ldo25: Some(Ldo25 {
        reg: 0x0037,
        bit: 1 << 7,
    }),
    efuse_grant: false,
    efuse: layout(0xd0),
    lps_deep_mode: 1,
    band_5g: true,
    pfm_wowl_twice: false,
    pcie_clkdly_zero: false,
    pcie_comp_timeout_dis: false,
    pcie_aux_fast_clk_from_cut: None,
    cf_l_rfe: None,
    clkreq_pad_low_rfe: None,
    rx_no_aspm_intel_bridge: false,
    recover_bt_device: false,
};

/// `rtw8822c_hw_spec`.
pub const RTL8822C: ChipInfo = ChipInfo {
    id: ChipId::Rtl8822C,
    name: "RTL8822CE",
    fw_name: "rtw88/rtw8822c_fw.bin",
    phy_efuse_size: 512,
    ptct_efuse_size: 124,
    rsvd_drv_pg_num: 16,
    csi_buf_pg_num: 50,
    sys_func_en: 0xd8,
    pwr_on: seq::CARD_ENABLE_FLOW_8822C,
    pwr_off: seq::CARD_DISABLE_FLOW_8822C,
    intf_gen1: seq::PCIE_GEN1_PARAM_8822C,
    intf_gen2: seq::PCIE_GEN2_PARAM_8822C,
    // linux: rtw8822c_cfg_ldo25(): REG_ANAPARLDO_POW_MAC, BIT_LDOE25_PON
    ldo25: Some(Ldo25 {
        reg: 0x0029,
        bit: 1 << 0,
    }),
    efuse: EfuseLayout {
        mac_addr: 0x120,
        thermal: (0xd0, Some(0xd1)),
        pa_lna: false,
        xtal_mask: 0x7f,
        rfe: true,
    },
    lps_deep_mode: 1 | 2,
    pcie_clkdly_zero: true,
    // linux: rtw_pci_interface_cfg(): cut_version >= RTW_CHIP_VER_CUT_D
    pcie_aux_fast_clk_from_cut: Some(3),
    cf_l_rfe: Some(5),
    clkreq_pad_low_rfe: Some(6),
    ..RTL8822B
};

/// `rtw8821c_hw_spec`.
pub const RTL8821C: ChipInfo = ChipInfo {
    id: ChipId::Rtl8821C,
    name: "RTL8821CE",
    fw_name: "rtw88/rtw8821c_fw.bin",
    phy_efuse_size: 512,
    log_efuse_size: 512,
    txff_size: 65536,
    rxff_size: 16384,
    sys_func_en: 0xd8,
    pwr_on: seq::CARD_ENABLE_FLOW_8821C,
    pwr_off: seq::CARD_DISABLE_FLOW_8821C,
    page_table: PageTable {
        hq: 16,
        nq: 16,
        lq: 16,
        exq: 14,
        gapq: 1,
    },
    intf_gen1: seq::PCIE_GEN1_PARAM_8821C,
    intf_gen2: seq::PCIE_GEN2_PARAM_8821C,
    pcie_comp_timeout_dis: true,
    rx_no_aspm_intel_bridge: true,
    recover_bt_device: true,
    ..RTL8822B
};

/// `rtw8723d_hw_spec`.
pub const RTL8723D: ChipInfo = ChipInfo {
    id: ChipId::Rtl8723D,
    name: "RTL8723DE",
    fw_name: "rtw88/rtw8723d_fw.bin",
    wcpu: Wcpu::W8051,
    tx_pkt_desc_sz: 40,
    phy_efuse_size: 512,
    log_efuse_size: 512,
    ptct_efuse_size: 96 + 1,
    txff_size: 32768,
    rxff_size: 16384,
    sys_func_en: 0xfd,
    pwr_on: seq::CARD_ENABLE_FLOW_8723D,
    pwr_off: seq::CARD_DISABLE_FLOW_8723D,
    page_table: PageTable {
        hq: 12,
        nq: 2,
        lq: 2,
        exq: 0,
        gapq: 1,
    },
    prioq: PRIOQ_8723X,
    intf_gen1: seq::PCIE_GEN1_PARAM_8723D,
    intf_gen2: seq::PCIE_GEN2_PARAM_8723D,
    // linux: __rtw8723x_cfg_ldo25(false): REG_LDO_EFUSE_CTRL + 3, BIT_LDO25_EN
    ldo25: Some(Ldo25 {
        reg: 0x0037,
        bit: 1 << 7,
    }),
    efuse_grant: true,
    efuse: EfuseLayout {
        rfe: false,
        ..layout(0xd0)
    },
    lps_deep_mode: 0,
    band_5g: false,
    pfm_wowl_twice: true,
    ..RTL8822B
};

/// `rtw8814a_hw_spec`.
pub const RTL8814A: ChipInfo = ChipInfo {
    id: ChipId::Rtl8814A,
    name: "RTL8814AE",
    fw_name: "rtw88/rtw8814a_fw.bin",
    tx_pkt_desc_sz: 40,
    log_efuse_size: 512,
    ptct_efuse_size: 0,
    txff_size: (2048 - 10) * 128,
    rxff_size: 23552,
    sys_func_en: 0xdc,
    pwr_on: seq::CARD_ENABLE_FLOW_8814A,
    pwr_off: seq::CARD_DISABLE_FLOW_8814A,
    rqpn: Rqpn {
        vo: DmaMapping::High,
        vi: DmaMapping::Normal,
        be: DmaMapping::Low,
        bk: DmaMapping::Low,
        mg: DmaMapping::High,
        hi: DmaMapping::High,
    },
    page_table: PageTable {
        hq: 32,
        nq: 32,
        lq: 32,
        exq: 32,
        gapq: 0,
    },
    intf_gen1: &[],
    intf_gen2: &[],
    ltecoex: false,
    hw_feature_report: false,
    // linux: rtw8814a_cfg_ldo25() is empty
    ldo25: None,
    efuse_grant: true,
    ..RTL8822B
};

/// Every row.
pub const CHIPS: [&ChipInfo; 5] = [&RTL8822B, &RTL8822C, &RTL8821C, &RTL8723D, &RTL8814A];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_are_consistent() {
        for c in CHIPS {
            assert!(c.ptct_efuse_size < c.phy_efuse_size, "{}", c.name);
            assert!(
                usize::from(c.efuse.mac_addr) + 6 <= usize::from(c.log_efuse_size),
                "{}",
                c.name
            );
            assert!(!c.pwr_on.is_empty() && !c.pwr_off.is_empty(), "{}", c.name);
            assert_eq!(c.page_size, 128);
        }
        assert!(RTL8822B.is_3081() && !RTL8723D.is_3081());
    }
}
