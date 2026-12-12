//! What each chip is: one [`ChipInfo`] row per supported part, the PCIe
//! half of it ([`PciInfo`], Linux `struct rtw89_pci_info` in
//! `rtw8852ae.c`, `rtw8852be.c`, `rtw8851be.c`, `rtw8852ce.c`,
//! `rtw8922ae.c`) and the DMA channel register sets
//! (`rtw89_pci_ch_dma_addr_set`, `_v1`, `_be`).
//!
//! Every place Linux branches on `chip_id` or calls through a `pci_info`
//! function pointer is a field here: code reads `chip.pci.rings.rx_ring_eq_is_full`,
//! `chip.pci.intr` or `chip.power_on` and never matches on the chip.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use hw::mmio::Reg;

use crate::irq::{self, IntrLayout, IntrMasks};
use crate::mac::{self, DleMem};
use crate::pcie;
use crate::power;
use crate::prog::Op;
use crate::regs::{self, bits::*};
use crate::wire::bd::RppFormat;
use crate::wire::fw::PartSize;
use crate::wire::rxdesc::RxdFormat;
use crate::wire::txwd::{FwcmdFormat, TxwdFormat};

/// `enum rtw89_core_chip_id`, the parts this crate has rows for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ChipId {
    /// `RTL8852A` (RTL8852AE).
    Rtl8852A,
    /// `RTL8852B` (RTL8852BE).
    Rtl8852B,
    /// `RTL8851B` (RTL8851BE).
    Rtl8851B,
    /// `RTL8852C` (RTL8852CE).
    Rtl8852C,
    /// `RTL8922A` (RTL8922AE).
    Rtl8922A,
}

/// `enum rtw89_chip_gen`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Generation {
    /// 802.11ax (`RTW89_CHIP_AX`).
    Ax,
    /// 802.11be (`RTW89_CHIP_BE`).
    Be,
}

/// The 13 TX DMA channels (`enum rtw89_tx_channel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum TxCh {
    /// `RTW89_TXCH_ACH0` (best effort, band 0).
    Ach0 = 0,
    /// `RTW89_TXCH_ACH1`.
    Ach1 = 1,
    /// `RTW89_TXCH_ACH2`.
    Ach2 = 2,
    /// `RTW89_TXCH_ACH3`.
    Ach3 = 3,
    /// `RTW89_TXCH_ACH4` (band 1).
    Ach4 = 4,
    /// `RTW89_TXCH_ACH5`.
    Ach5 = 5,
    /// `RTW89_TXCH_ACH6`.
    Ach6 = 6,
    /// `RTW89_TXCH_ACH7`.
    Ach7 = 7,
    /// `RTW89_TXCH_CH8`: management, band 0.
    Ch8 = 8,
    /// `RTW89_TXCH_CH9`: high queue, band 0.
    Ch9 = 9,
    /// `RTW89_TXCH_CH10`: management, band 1.
    Ch10 = 10,
    /// `RTW89_TXCH_CH11`: high queue, band 1.
    Ch11 = 11,
    /// `RTW89_TXCH_CH12`: firmware commands (FWCMD).
    Ch12 = 12,
}

impl TxCh {
    /// Every channel in order.
    pub const ALL: [TxCh; 13] = [
        TxCh::Ach0,
        TxCh::Ach1,
        TxCh::Ach2,
        TxCh::Ach3,
        TxCh::Ach4,
        TxCh::Ach5,
        TxCh::Ach6,
        TxCh::Ach7,
        TxCh::Ch8,
        TxCh::Ch9,
        TxCh::Ch10,
        TxCh::Ch11,
        TxCh::Ch12,
    ];

    /// The channel number.
    #[inline]
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    /// The channel with this number.
    #[inline]
    #[must_use]
    pub const fn from_index(i: u8) -> Option<Self> {
        if (i as usize) < Self::ALL.len() {
            Some(Self::ALL[i as usize])
        } else {
            None
        }
    }
}

/// The two RX DMA channels (`enum rtw89_rx_channel`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum RxCh {
    /// `RTW89_RXCH_RXQ`: frames and firmware events.
    Rxq = 0,
    /// `RTW89_RXCH_RPQ`: TX release reports.
    Rpq = 1,
}

/// One DMA channel's registers (`struct rtw89_pci_ch_dma_addr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChAddr {
    /// The 16-bit ring length register.
    pub num: u32,
    /// The index register: host write pointer (11:0) and device read
    /// pointer (27:16); the doorbell.
    pub idx: u32,
    /// `*_BDRAM_CTRL`, 0 if the chip has none.
    pub bdram: u32,
    /// `*_DESA_L`.
    pub desa_l: u32,
    /// `*_DESA_H`.
    pub desa_h: u32,
}

/// A chip's DMA channel registers (`struct rtw89_pci_ch_dma_addr_set`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmaAddrSet {
    /// TX channels, by [`TxCh`].
    pub tx: [ChAddr; 13],
    /// RX channels, by [`RxCh`].
    pub rx: [ChAddr; 2],
}

const fn r(r: Reg<u32>) -> u32 {
    r.offset as u32
}
const fn r16(r: Reg<u16>) -> u32 {
    r.offset as u32
}

const fn ax_tx(i: usize) -> ChAddr {
    ChAddr {
        num: r16(regs::ACH0_TXBD_NUM.at(i, 2)),
        idx: r(regs::ACH0_TXBD_IDX.at(i, 4)),
        bdram: r(regs::ACH0_BDRAM_CTRL.at(i, 4)),
        desa_l: r(regs::ACH0_TXBD_DESA_L.at(i, 8)),
        desa_h: r(regs::ACH0_TXBD_DESA_H.at(i, 8)),
    }
}

/// `rtw89_pci_ch_dma_addr_set`: RTL8852A, RTL8852B, RTL8851B.
pub const DMA_AX: DmaAddrSet = DmaAddrSet {
    tx: [
        ax_tx(0),
        ax_tx(1),
        ax_tx(2),
        ax_tx(3),
        ax_tx(4),
        ax_tx(5),
        ax_tx(6),
        ax_tx(7),
        ax_tx(8),
        ax_tx(9),
        ChAddr {
            num: r16(regs::CH10_TXBD_NUM),
            idx: r(regs::CH10_TXBD_IDX),
            bdram: r(regs::CH10_BDRAM_CTRL),
            desa_l: r(regs::CH10_TXBD_DESA_L),
            desa_h: r(regs::CH10_TXBD_DESA_H),
        },
        ChAddr {
            num: r16(regs::CH11_TXBD_NUM),
            idx: r(regs::CH11_TXBD_IDX),
            bdram: r(regs::CH11_BDRAM_CTRL),
            desa_l: r(regs::CH11_TXBD_DESA_L),
            desa_h: r(regs::CH11_TXBD_DESA_H),
        },
        ChAddr {
            num: r16(regs::CH12_TXBD_NUM),
            idx: r(regs::CH12_TXBD_IDX),
            bdram: r(regs::CH12_BDRAM_CTRL),
            desa_l: r(regs::CH12_TXBD_DESA_L),
            desa_h: r(regs::CH12_TXBD_DESA_H),
        },
    ],
    rx: [
        ChAddr {
            num: r16(regs::RXQ_RXBD_NUM),
            idx: r(regs::RXQ_RXBD_IDX),
            bdram: 0,
            desa_l: r(regs::RXQ_RXBD_DESA_L),
            desa_h: r(regs::RXQ_RXBD_DESA_H),
        },
        ChAddr {
            num: r16(regs::RPQ_RXBD_NUM),
            idx: r(regs::RPQ_RXBD_IDX),
            bdram: 0,
            desa_l: r(regs::RPQ_RXBD_DESA_L),
            desa_h: r(regs::RPQ_RXBD_DESA_H),
        },
    ],
};

const fn ax_v1_tx(i: usize) -> ChAddr {
    // linux: DEF_TXCHADDRS(info, ACHn, _V1): num and idx keep the first layout.
    ChAddr {
        num: r16(regs::ACH0_TXBD_NUM.at(i, 2)),
        idx: r(regs::ACH0_TXBD_IDX.at(i, 4)),
        bdram: r(regs::ACH0_BDRAM_CTRL_V1.at(i, 4)),
        desa_l: r(regs::ACH0_TXBD_DESA_L_V1.at(i, 8)),
        desa_h: r(regs::ACH0_TXBD_DESA_L_V1.at(i, 8)) + 4,
    }
}

/// `rtw89_pci_ch_dma_addr_set_v1`: RTL8852C.
pub const DMA_AX_V1: DmaAddrSet = DmaAddrSet {
    tx: [
        ax_v1_tx(0),
        ax_v1_tx(1),
        ax_v1_tx(2),
        ax_v1_tx(3),
        ax_v1_tx(4),
        ax_v1_tx(5),
        ax_v1_tx(6),
        ax_v1_tx(7),
        ax_v1_tx(8),
        ax_v1_tx(9),
        ChAddr {
            num: r16(regs::CH10_TXBD_NUM_V1),
            idx: r(regs::CH10_TXBD_IDX_V1),
            bdram: r(regs::CH10_BDRAM_CTRL_V1),
            desa_l: r(regs::CH10_TXBD_DESA_L_V1),
            desa_h: r(regs::CH10_TXBD_DESA_L_V1) + 4,
        },
        ChAddr {
            num: r16(regs::CH11_TXBD_NUM_V1),
            idx: r(regs::CH11_TXBD_IDX_V1),
            bdram: r(regs::CH11_BDRAM_CTRL_V1),
            desa_l: r(regs::CH11_TXBD_DESA_L_V1),
            desa_h: r(regs::CH11_TXBD_DESA_L_V1) + 4,
        },
        ChAddr {
            num: r16(regs::CH12_TXBD_NUM),
            idx: r(regs::CH12_TXBD_IDX),
            bdram: r(regs::CH12_BDRAM_CTRL_V1),
            desa_l: r(regs::CH12_TXBD_DESA_L_V1),
            desa_h: r(regs::CH12_TXBD_DESA_L_V1) + 4,
        },
    ],
    rx: [
        ChAddr {
            num: r16(regs::RXQ_RXBD_NUM_V1),
            idx: r(regs::RXQ_RXBD_IDX_V1),
            bdram: 0,
            desa_l: r(regs::RXQ_RXBD_DESA_L_V1),
            desa_h: r(regs::RXQ_RXBD_DESA_L_V1) + 4,
        },
        ChAddr {
            num: r16(regs::RPQ_RXBD_NUM_V1),
            idx: r(regs::RPQ_RXBD_IDX_V1),
            bdram: 0,
            desa_l: r(regs::RPQ_RXBD_DESA_L_V1),
            desa_h: r(regs::RPQ_RXBD_DESA_L_V1) + 4,
        },
    ],
};

const fn be_tx(i: usize) -> ChAddr {
    ChAddr {
        num: r16(regs::BE_CH0_TXBD_NUM_V1.at(i, 2)),
        idx: r(regs::BE_CH0_TXBD_IDX_V1.at(i, 4)),
        bdram: 0,
        desa_l: r(regs::BE_CH0_TXBD_DESA_L_V1.at(i, 8)),
        desa_h: r(regs::BE_CH0_TXBD_DESA_L_V1.at(i, 8)) + 4,
    }
}

/// `rtw89_pci_ch_dma_addr_set_be`: RTL8922A.
pub const DMA_BE: DmaAddrSet = DmaAddrSet {
    tx: [
        be_tx(0),
        be_tx(1),
        be_tx(2),
        be_tx(3),
        be_tx(4),
        be_tx(5),
        be_tx(6),
        be_tx(7),
        be_tx(8),
        be_tx(9),
        be_tx(10),
        be_tx(11),
        be_tx(12),
    ],
    rx: [
        ChAddr {
            num: r16(regs::BE_RXQ0_RXBD_NUM_V1),
            idx: r(regs::BE_RXQ0_RXBD_IDX_V1),
            bdram: 0,
            desa_l: r(regs::BE_RXQ0_RXBD_DESA_L_V1),
            desa_h: r(regs::BE_RXQ0_RXBD_DESA_L_V1) + 4,
        },
        ChAddr {
            num: r16(regs::BE_RPQ0_RXBD_NUM_V1),
            idx: r(regs::BE_RPQ0_RXBD_IDX_V1),
            bdram: 0,
            desa_l: r(regs::BE_RPQ0_RXBD_DESA_L_V1),
            desa_h: r(regs::BE_RPQ0_RXBD_DESA_L_V1) + 4,
        },
    ],
};

/// One TX channel's share of the BD RAM (`struct rtw89_pci_bd_ram`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BdRam {
    /// `start_idx`.
    pub start_idx: u8,
    /// `max_num`.
    pub max_num: u8,
    /// `min_num`.
    pub min_num: u8,
}

impl BdRam {
    /// The `*_BDRAM_CTRL` value (`BDRAM_SIDX_MASK | BDRAM_MAX_MASK | BDRAM_MIN_MASK`).
    #[inline]
    #[must_use]
    pub const fn encode(self) -> u32 {
        ((self.start_idx as u32) << BDRAM_SIDX_SHIFT)
            | ((self.max_num as u32) << BDRAM_MAX_SHIFT)
            | ((self.min_num as u32) << BDRAM_MIN_SHIFT)
    }
}

#[allow(clippy::unnecessary_wraps)]
const fn b(start_idx: u8, max_num: u8, min_num: u8) -> Option<BdRam> {
    Some(BdRam {
        start_idx,
        max_num,
        min_num,
    })
}

/// `rtw89_bd_ram_table_dual`.
pub const BD_RAM_DUAL: [Option<BdRam>; 13] = [
    b(0, 5, 2),
    b(5, 5, 2),
    b(10, 5, 2),
    b(15, 5, 2),
    b(20, 5, 2),
    b(25, 5, 2),
    b(30, 5, 2),
    b(35, 5, 2),
    b(40, 5, 1),
    b(45, 5, 1),
    b(50, 5, 1),
    b(55, 5, 1),
    b(60, 4, 1),
];

/// `rtw89_bd_ram_table_single`.
pub const BD_RAM_SINGLE: [Option<BdRam>; 13] = [
    b(0, 5, 2),
    b(5, 5, 2),
    b(10, 5, 2),
    b(15, 5, 2),
    None,
    None,
    None,
    None,
    b(20, 4, 1),
    b(24, 4, 1),
    None,
    None,
    b(28, 4, 1),
];

/// A register and the bits of it an operation touches (`struct rtw89_reg_def`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegBits {
    /// The register.
    pub reg: u32,
    /// The bits.
    pub mask: u32,
}

const fn rb(reg: Reg<u32>, mask: u32) -> RegBits {
    RegBits {
        reg: reg.offset as u32,
        mask,
    }
}

/// How the data path treats a chip's rings (`rx_ring_eq_is_full`,
/// `check_rx_tag`, `no_rxbd_fs`, `rpp_fmt_size`, `.fill_txaddr_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingRules {
    /// `rx_ring_eq_is_full`: an RX ring whose host index equals the device
    /// index is full, not empty, so the host index starts at `len - 1` and
    /// the next buffer is one past it.
    pub rx_ring_eq_is_full: bool,
    /// `check_rx_tag`: every RX buffer carries a 13-bit sequence tag the
    /// driver checks before trusting the buffer.
    pub check_rx_tag: bool,
    /// `no_rxbd_fs`: the device does not set `FS`; a buffer is a first
    /// segment when no packet is in progress.
    pub no_rxbd_fs: bool,
    /// The release report format on RPQ.
    pub rpp: RppFormat,
    /// v1 address info (`rtw89_pci_fill_txaddr_info_v1()`) or v0.
    pub addr_info_v1: bool,
    /// `tx_dma_ch_mask`: channels the chip lacks.
    pub tx_dma_ch_mask: u16,
}

/// The PCIe DMA engine's mode settings (`rtw89_pci_mode_op()` inputs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcieMode {
    /// `txbd_trunc_mode`/`rxbd_trunc_mode == MAC_AX_BD_TRUNC` sets the
    /// trunc bits only on this cut (RTL8852A CBV), `None` never.
    pub trunc_on_cv: Option<u8>,
    /// `MAC_AX_BD_NORM` clears them on this chip (RTL8852A/B); all rows
    /// here are `TRUNC`, so this is unused data kept for the table.
    pub norm_clears: bool,
    /// The register and masks of the burst sizes.
    pub burst: Option<(u32, u32, u32)>,
    /// `tx_burst`.
    pub tx_burst: u32,
    /// `rx_burst`.
    pub rx_burst: u32,
    /// `MAC_AX_TAG_MULTI` sets `LATENCY_CONTROL` in `PCIE_INIT_CFG1`.
    pub latency_control: bool,
    /// `multi_tag_num` into `exp_ctrl_reg`'s `max_tag_num_mask`.
    pub multi_tag_num: u32,
    /// The register and masks of the WD DMA intervals.
    pub wd_itvl: Option<(u32, u32, u32)>,
    /// `wd_dma_idle_intvl`.
    pub wd_dma_idle_intvl: u32,
    /// `wd_dma_act_intvl`.
    pub wd_dma_act_intvl: u32,
}

/// The PCIe half of a chip (`struct rtw89_pci_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciInfo {
    /// Data-path rules.
    pub rings: RingRules,
    /// DMA mode settings.
    pub mode: PcieMode,
    /// `init_cfg_reg`.
    pub init_cfg_reg: u32,
    /// `txhci_en_bit`.
    pub txhci_en_bit: u32,
    /// `rxhci_en_bit`.
    pub rxhci_en_bit: u32,
    /// `rxbd_mode_bit`.
    pub rxbd_mode_bit: u32,
    /// `exp_ctrl_reg`.
    pub exp_ctrl_reg: u32,
    /// `max_tag_num_mask`.
    pub max_tag_num_mask: u32,
    /// `rxbd_rwptr_clr_reg`.
    pub rxbd_rwptr_clr_reg: u32,
    /// `txbd_rwptr_clr2_reg` (0: none).
    pub txbd_rwptr_clr2_reg: u32,
    /// The ring index clear bits of `R_AX_TXBD_RWPTR_CLR1` (`rtw89_pci_clr_idx_all_ax()`).
    pub txbd_clr1: u32,
    /// `dma_io_stop`.
    pub dma_io_stop: RegBits,
    /// `dma_stop1`.
    pub dma_stop1: RegBits,
    /// `dma_stop2` (reg 0: none).
    pub dma_stop2: RegBits,
    /// `dma_busy1`.
    pub dma_busy1: RegBits,
    /// `dma_busy2_reg` (0: none).
    pub dma_busy2_reg: u32,
    /// `dma_busy3_reg`.
    pub dma_busy3_reg: u32,
    /// `dma_addr_set`.
    pub dma: &'static DmaAddrSet,
    /// `bd_ram_table`.
    pub bd_ram: Option<&'static [Option<BdRam>; 13]>,
    /// The interrupt registers and decode (`isr_def`, `*_intr*` functions).
    pub intr: &'static IntrLayout,
    /// The interrupt masks (`config_intr_mask`).
    pub masks: &'static IntrMasks,
    /// The register steps of `rtw89_pci_ops_mac_pre_init_ax()` before it
    /// stops DMA (BER, prefetch, L1 off, deglitch, LDO, MDIO tuning, ..).
    pub pre_init: &'static [Op],
    /// The register steps of `rtw89_pci_ops_mac_pre_init_be()` after the
    /// BD RAM bound (debounce, LDO, PCIe settings, PCIe SER); empty on AX.
    pub pre_init_late: &'static [Op],
    /// The LTR registers of `rtw89_pci_ltr_set()` (`None`: the chip's LTR
    /// programming is not implemented).
    pub ltr_v0: bool,
    /// `rtw89_pci_ops_mac_post_init_ax()` sets `HOST_ADDR_INFO_8B_SEL` again
    /// (RTL8852A and 885xB).
    pub post_init_8b_sel: bool,
    /// RTL8852A's LTR software trigger (`R_AX_LTR_CTRL_0`'s `APP_LTR_*`).
    pub ltr_sw_trigger: bool,
    /// The TX/RX stop for SER level 1 is done by the PCIe block
    /// (`rtw89_pci_lv1rst_stop_dma_ax()` returns at once on RTL8852C).
    pub lv1_dma: bool,
}

/// What one chip is (`struct rtw89_chip_info` with its `rtw89_driver_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipInfo {
    /// The chip.
    pub id: ChipId,
    /// Marketing name of the PCIe part.
    pub name: &'static str,
    /// Generation.
    pub generation: Generation,
    /// `fw_basename` (`request_firmware()` tries `<base>-<n>.bin` from
    /// `fw_format_max` down to `<base>.bin`; see [`ChipInfo::fw_name`]).
    pub fw_basename: &'static str,
    /// `fw_format_max`.
    pub fw_format_max: u8,
    /// The PCIe half.
    pub pci: &'static PciInfo,
    /// `pwr_on_seq` / `pwr_on_func` as a table (`None`: not implemented).
    pub power_on: Option<&'static [Op]>,
    /// `pwr_off_seq` / `pwr_off_func` as a table.
    pub power_off: Option<&'static [Op]>,
    /// `mac->reset_pwr_state()` as a table (BE: `rtw89_mac_reset_pwr_state_be()`,
    /// which powers a MAC left on down itself); `None` is the AX check
    /// (`rtw89_mac_reset_pwr_state_ax()`: a MAC left on is an error and
    /// `rtw89_mac_pwr_on()` powers off and retries).
    pub reset_pwr: Option<&'static [Op]>,
    /// `chip->ops->enable_bb_rf()` as a table.
    pub bb_rf: &'static [Op],
    /// `hci_func_en_addr`.
    pub hci_func_en_addr: u32,
    /// `mac->hci_func_en()` and `mac->dmac_func_pre_en()` as one table
    /// (`rtw89_mac_hci_func_en_ax()`/`_be()`,
    /// `rtw89_mac_dmac_func_pre_en_ax()`/`_be()`).
    pub dmac_pre: &'static [Op],
    /// `mac->fwdl_preconfig()` (BE: `rtw89_mac_fwdl_preconfig_be()`; AX has none).
    pub fwdl_preconfig: &'static [Op],
    /// `R_BE_SECURE_BOOT_MALLOC_INFO` before the normal firmware
    /// (`rtw89_fw_download_suit()`, RTL8922A); 0: not written.
    pub secure_boot_malloc: u32,
    /// Extra `dle_clk_en_ax()` bits (RTL8851B's `AXIDMA_CLK_EN`).
    pub dle_clk_extra: u32,
    /// `rtw89_is_rtl885xb()`: `SEC_IDMEM_SIZE_CONFIG` at CPU enable and
    /// the APB-wrap watchdog disable.
    pub is_885xb: bool,
    /// The download-mode DLE layout and HFC pre-cost (`RTW89_QTA_DLFW`).
    pub dle_dlfw: Option<DleMem>,
    /// The WD body layout of data frames.
    pub txwd: TxwdFormat,
    /// The descriptor in front of an H2C.
    pub fwcmd: FwcmdFormat,
    /// The RX descriptor layout.
    pub rxd: RxdFormat,
    /// RTL8852C's 3-bit RX `BW` field.
    pub rxd_narrow_bw: bool,
    /// How download parts are sized.
    pub fw_part: PartSize,
    /// The halt/C2H/H2C register mailbox: `h2c_ctrl_reg`, `c2h_ctrl_reg`.
    pub h2c_regs: (u32, u32),
}

impl ChipInfo {
    /// `rtw89_fw_get_filename()` for `format` (`<base>.bin` for 0,
    /// `<base>-<n>.bin` otherwise), written into `buf`; returns the name.
    pub fn fw_name<'a>(&self, format: u8, buf: &'a mut [u8; 40]) -> &'a str {
        let mut w = Cursor {
            buf: &mut buf[..],
            at: 0,
        };
        let _ = if format == 0 {
            core::fmt::write(&mut w, format_args!("{}.bin", self.fw_basename))
        } else {
            core::fmt::write(&mut w, format_args!("{}-{}.bin", self.fw_basename, format))
        };
        let n = w.at;
        core::str::from_utf8(&buf[..n]).unwrap_or("")
    }

    /// The register map a tracer or auditor should decode this chip with.
    #[must_use]
    pub const fn regs(&self) -> hw::regmap::RegMap {
        match self.id {
            ChipId::Rtl8852C => regs::AX_V1,
            ChipId::Rtl8922A => regs::BE,
            _ => regs::AX,
        }
    }
}

struct Cursor<'a> {
    buf: &'a mut [u8],
    at: usize,
}

impl core::fmt::Write for Cursor<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.at + s.len();
        if end > self.buf.len() {
            return Err(core::fmt::Error);
        }
        self.buf[self.at..end].copy_from_slice(s.as_bytes());
        self.at = end;
        Ok(())
    }
}

/// `MAC_AX_TX_BURST_2048B`.
const TX_BURST_2048B: u32 = 7;
/// `MAC_AX_RX_BURST_128B`.
const RX_BURST_128B: u32 = 3;
/// `MAC_AX_TX_BURST_V1_256B`.
const TX_BURST_V1_256B: u32 = 2;
/// `MAC_AX_RX_BURST_V1_128B`.
const RX_BURST_V1_128B: u32 = 1;
/// `MAC_AX_WD_DMA_INTVL_256NS`.
const WD_DMA_INTVL_256NS: u32 = 1;
/// `MAC_AX_TAG_NUM_8`.
const TAG_NUM_8: u32 = 7;

const MODE_AX: PcieMode = PcieMode {
    trunc_on_cv: None,
    norm_clears: true,
    burst: Some((
        r(regs::PCIE_INIT_CFG1),
        B_AX_PCIE_MAX_TXDMA_MASK,
        B_AX_PCIE_MAX_RXDMA_MASK,
    )),
    tx_burst: TX_BURST_2048B,
    rx_burst: RX_BURST_128B,
    latency_control: true,
    multi_tag_num: TAG_NUM_8,
    wd_itvl: Some((r(regs::PCIE_INIT_CFG2), B_AX_WD_ITVL_IDLE, B_AX_WD_ITVL_ACT)),
    wd_dma_idle_intvl: WD_DMA_INTVL_256NS,
    wd_dma_act_intvl: WD_DMA_INTVL_256NS,
};

const RULES_AX: RingRules = RingRules {
    rx_ring_eq_is_full: false,
    check_rx_tag: false,
    no_rxbd_fs: false,
    rpp: RppFormat::V0,
    addr_info_v1: false,
    tx_dma_ch_mask: 0,
};

/// `tx_dma_ch_mask` of the single-band parts: ACH4..7, CH10, CH11.
pub const SINGLE_BAND_MASK: u16 = 0xf << 4 | 1 << 10 | 1 << 11;

const AX_COMMON: PciInfo = PciInfo {
    rings: RULES_AX,
    mode: MODE_AX,
    init_cfg_reg: r(regs::PCIE_INIT_CFG1),
    txhci_en_bit: B_AX_TXHCI_EN,
    rxhci_en_bit: B_AX_RXHCI_EN,
    rxbd_mode_bit: B_AX_RXBD_MODE,
    exp_ctrl_reg: r(regs::PCIE_EXP_CTRL),
    max_tag_num_mask: B_AX_MAX_TAG_NUM,
    rxbd_rwptr_clr_reg: r(regs::RXBD_RWPTR_CLR),
    txbd_rwptr_clr2_reg: r(regs::TXBD_RWPTR_CLR2),
    txbd_clr1: B_AX_CLR_ACH0_3_IDX
        | B_AX_CLR_ACH4_7_IDX
        | B_AX_CLR_CH8_IDX
        | B_AX_CLR_CH9_IDX
        | B_AX_CLR_CH12_IDX,
    dma_io_stop: rb(regs::PCIE_DMA_STOP1, B_AX_STOP_PCIEIO),
    dma_stop1: rb(regs::PCIE_DMA_STOP1, B_AX_TX_STOP1_MASK),
    dma_stop2: rb(regs::PCIE_DMA_STOP2, B_AX_TX_STOP2_ALL),
    dma_busy1: rb(regs::PCIE_DMA_BUSY1, DMA_BUSY1_CHECK),
    dma_busy2_reg: r(regs::PCIE_DMA_BUSY2),
    dma_busy3_reg: r(regs::PCIE_DMA_BUSY1),
    dma: &DMA_AX,
    bd_ram: Some(&BD_RAM_DUAL),
    intr: &irq::LAYOUT_AX,
    masks: &irq::MASKS_AX,
    pre_init: pcie::PRE_INIT_8852A,
    pre_init_late: &[],
    ltr_v0: true,
    post_init_8b_sel: true,
    ltr_sw_trigger: false,
    lv1_dma: true,
};

/// `rtw8852a_pci_info`.
pub const PCI_8852A: PciInfo = PciInfo {
    mode: PcieMode {
        trunc_on_cv: Some(power::CHIP_CBV),
        ..MODE_AX
    },
    ltr_sw_trigger: true,
    ..AX_COMMON
};

/// `rtw8852b_pci_info` (also `rtw8851b_pci_info`, which is identical but
/// for the 8851B interrupt workaround bit).
pub const PCI_8852B: PciInfo = PciInfo {
    rings: RingRules {
        tx_dma_ch_mask: SINGLE_BAND_MASK,
        ..RULES_AX
    },
    txbd_rwptr_clr2_reg: 0,
    txbd_clr1: B_AX_CLR_ACH0_3_IDX | B_AX_CLR_CH8_IDX | B_AX_CLR_CH9_IDX | B_AX_CLR_CH12_IDX,
    dma_stop1: rb(regs::PCIE_DMA_STOP1, B_AX_TX_STOP1_MASK_V1),
    dma_stop2: RegBits { reg: 0, mask: 0 },
    dma_busy1: rb(regs::PCIE_DMA_BUSY1, DMA_BUSY1_CHECK_V1),
    dma_busy2_reg: 0,
    bd_ram: Some(&BD_RAM_SINGLE),
    pre_init: pcie::PRE_INIT_885XB,
    ..AX_COMMON
};

/// `rtw8851b_pci_info`.
pub const PCI_8851B: PciInfo = PciInfo {
    masks: &irq::MASKS_AX_8851B,
    ..PCI_8852B
};

/// `rtw8852c_pci_info`.
pub const PCI_8852C: PciInfo = PciInfo {
    rings: RingRules {
        addr_info_v1: true,
        ..RULES_AX
    },
    mode: PcieMode {
        trunc_on_cv: None,
        norm_clears: false,
        burst: Some((
            r(regs::HAXI_INIT_CFG1),
            B_AX_HAXI_MAX_TXDMA_MASK,
            B_AX_HAXI_MAX_RXDMA_MASK,
        )),
        tx_burst: TX_BURST_V1_256B,
        rx_burst: RX_BURST_V1_128B,
        latency_control: false,
        multi_tag_num: TAG_NUM_8,
        wd_itvl: Some((
            r(regs::HAXI_INIT_CFG1),
            B_AX_WD_ITVL_IDLE_V1_MASK,
            B_AX_WD_ITVL_ACT_V1_MASK,
        )),
        wd_dma_idle_intvl: WD_DMA_INTVL_256NS,
        wd_dma_act_intvl: WD_DMA_INTVL_256NS,
    },
    init_cfg_reg: r(regs::HAXI_INIT_CFG1),
    txhci_en_bit: B_AX_TXHCI_EN_V1,
    rxhci_en_bit: B_AX_RXHCI_EN_V1,
    rxbd_mode_bit: B_AX_RXBD_MODE_V1,
    exp_ctrl_reg: r(regs::HAXI_EXP_CTRL),
    max_tag_num_mask: B_AX_MAX_TAG_NUM_V1_MASK,
    rxbd_rwptr_clr_reg: r(regs::RXBD_RWPTR_CLR_V1),
    txbd_rwptr_clr2_reg: r(regs::TXBD_RWPTR_CLR2_V1),
    dma_io_stop: rb(regs::HAXI_INIT_CFG1, B_AX_STOP_AXI_MST),
    dma_stop1: rb(regs::HAXI_DMA_STOP1, B_AX_TX_STOP1_MASK),
    dma_stop2: rb(regs::HAXI_DMA_STOP2, B_AX_TX_STOP2_ALL),
    dma_busy1: rb(regs::HAXI_DMA_BUSY1, DMA_BUSY1_CHECK),
    dma_busy2_reg: r(regs::HAXI_DMA_BUSY2),
    dma_busy3_reg: r(regs::HAXI_DMA_BUSY3),
    dma: &DMA_AX_V1,
    intr: &irq::LAYOUT_AX_V1,
    masks: &irq::MASKS_AX_V1,
    pre_init: pcie::PRE_INIT_8852C,
    ltr_v0: false,
    post_init_8b_sel: false,
    lv1_dma: false,
    ..AX_COMMON
};

/// `rtw8922a_pci_info`.
pub const PCI_8922A: PciInfo = PciInfo {
    rings: RingRules {
        rx_ring_eq_is_full: true,
        check_rx_tag: true,
        no_rxbd_fs: true,
        rpp: RppFormat::V0,
        addr_info_v1: true,
        tx_dma_ch_mask: 0,
    },
    mode: PcieMode {
        trunc_on_cv: None,
        norm_clears: false,
        burst: None,
        tx_burst: TX_BURST_V1_256B,
        rx_burst: RX_BURST_V1_128B,
        latency_control: false,
        multi_tag_num: TAG_NUM_8,
        wd_itvl: None,
        wd_dma_idle_intvl: WD_DMA_INTVL_256NS,
        wd_dma_act_intvl: WD_DMA_INTVL_256NS,
    },
    init_cfg_reg: r(regs::BE_HAXI_INIT_CFG1),
    txhci_en_bit: B_BE_TXDMA_EN,
    rxhci_en_bit: B_BE_RXDMA_EN,
    rxbd_mode_bit: B_BE_RXQ_RXBD_MODE_MASK,
    exp_ctrl_reg: r(regs::BE_HAXI_EXP_CTRL_V1),
    max_tag_num_mask: B_BE_MAX_TAG_NUM_MASK,
    rxbd_rwptr_clr_reg: r(regs::BE_RXBD_RWPTR_CLR1_V1),
    // linux: .txbd_rwptr_clr2_reg = R_BE_TXBD_RWPTR_CLR1 (the BE clear is rtw89_pci_clr_idx_all_be())
    txbd_rwptr_clr2_reg: r(regs::BE_TXBD_RWPTR_CLR1),
    txbd_clr1: B_BE_CLR_ALL_IDX_MASK,
    dma_io_stop: rb(regs::BE_HAXI_INIT_CFG1, B_BE_STOP_AXI_MST),
    dma_stop1: rb(regs::BE_HAXI_DMA_STOP1, B_BE_TX_STOP1_MASK),
    dma_stop2: RegBits { reg: 0, mask: 0 },
    dma_busy1: rb(regs::BE_HAXI_DMA_BUSY1, DMA_BUSY1_CHECK_BE),
    dma_busy2_reg: 0,
    dma_busy3_reg: r(regs::BE_HAXI_DMA_BUSY1),
    dma: &DMA_BE,
    bd_ram: None,
    intr: &irq::LAYOUT_BE,
    masks: &irq::MASKS_BE,
    pre_init: pcie::PRE_INIT_8922A,
    pre_init_late: pcie::PRE_INIT_LATE_8922A,
    ltr_v0: false,
    post_init_8b_sel: false,
    ltr_sw_trigger: false,
    lv1_dma: false,
};

/// RTL8852AE.
pub const RTL8852A: ChipInfo = ChipInfo {
    id: ChipId::Rtl8852A,
    name: "RTL8852AE",
    generation: Generation::Ax,
    fw_basename: "rtw89/rtw8852a_fw",
    fw_format_max: 1,
    pci: &PCI_8852A,
    power_on: Some(power::RTL8852A_ON),
    power_off: Some(power::RTL8852A_OFF),
    reset_pwr: None,
    bb_rf: power::AX_BB_RF,
    hci_func_en_addr: r(regs::HCI_FUNC_EN),
    dmac_pre: mac::DMAC_PRE_AX,
    fwdl_preconfig: &[],
    secure_boot_malloc: 0,
    dle_clk_extra: 0,
    is_885xb: false,
    dle_dlfw: Some(mac::DLFW_8852A),
    txwd: TxwdFormat::V0,
    fwcmd: FwcmdFormat::TxwdBody,
    rxd: RxdFormat::Ax,
    rxd_narrow_bw: false,
    fw_part: PartSize::Fixed,
    h2c_regs: (r(regs::H2CREG_CTRL), r(regs::C2HREG_CTRL)),
};

/// RTL8852BE.
pub const RTL8852B: ChipInfo = ChipInfo {
    id: ChipId::Rtl8852B,
    name: "RTL8852BE",
    fw_basename: "rtw89/rtw8852b_fw",
    fw_format_max: 2,
    pci: &PCI_8852B,
    power_on: Some(power::RTL8852B_ON),
    power_off: Some(power::RTL8852B_OFF),
    is_885xb: true,
    dle_dlfw: Some(mac::DLFW_8852B),
    ..RTL8852A
};

/// RTL8851BE.
pub const RTL8851B: ChipInfo = ChipInfo {
    id: ChipId::Rtl8851B,
    name: "RTL8851BE",
    fw_basename: "rtw89/rtw8851b_fw",
    fw_format_max: 1,
    pci: &PCI_8851B,
    power_on: Some(power::RTL8851B_ON),
    power_off: Some(power::RTL8851B_OFF),
    dmac_pre: mac::DMAC_PRE_8851B,
    dle_clk_extra: B_AX_AXIDMA_CLK_EN,
    ..RTL8852B
};

/// RTL8852CE.
pub const RTL8852C: ChipInfo = ChipInfo {
    id: ChipId::Rtl8852C,
    name: "RTL8852CE",
    fw_basename: "rtw89/rtw8852c_fw",
    fw_format_max: 2,
    pci: &PCI_8852C,
    power_on: Some(power::RTL8852C_ON),
    power_off: Some(power::RTL8852C_OFF),
    bb_rf: power::RTL8852C_BB_RF,
    // R_AX_HCI_FUNC_EN_V1
    hci_func_en_addr: 0x7880,
    dmac_pre: mac::DMAC_PRE_8852C,
    is_885xb: false,
    dle_dlfw: Some(mac::DLFW_8852C),
    txwd: TxwdFormat::V1,
    fwcmd: FwcmdFormat::RxdShort,
    rxd_narrow_bw: true,
    ..RTL8852A
};

/// RTL8922AE: the BE generation (`rtw89_mac_gen_be`, `rtw89_pci_gen_be`).
pub const RTL8922A: ChipInfo = ChipInfo {
    id: ChipId::Rtl8922A,
    name: "RTL8922AE",
    generation: Generation::Be,
    fw_basename: "rtw89/rtw8922a_fw",
    fw_format_max: 4,
    pci: &PCI_8922A,
    power_on: Some(power::RTL8922A_ON),
    power_off: Some(power::RTL8922A_OFF),
    reset_pwr: Some(power::RTL8922A_RESET_PWR),
    bb_rf: power::RTL8922A_BB_RF,
    hci_func_en_addr: r(regs::BE_HCI_FUNC_EN),
    dmac_pre: mac::DMAC_PRE_8922A,
    fwdl_preconfig: mac::FWDL_PRECONFIG_BE,
    secure_boot_malloc: BE_SECURE_BOOT_MALLOC_8922A,
    dle_clk_extra: 0,
    is_885xb: false,
    dle_dlfw: Some(mac::DLFW_8922A),
    txwd: TxwdFormat::V2,
    fwcmd: FwcmdFormat::RxdShortV2,
    rxd: RxdFormat::Be,
    rxd_narrow_bw: false,
    fw_part: PartSize::FromHeader,
    h2c_regs: (0x8160, 0x8164),
};

/// Every row.
pub const ALL: [&ChipInfo; 5] = [&RTL8852A, &RTL8852B, &RTL8851B, &RTL8852C, &RTL8922A];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn addresses_match_linux() {
        assert_eq!(
            DMA_AX.tx[0],
            ChAddr {
                num: 0x1024,
                idx: 0x1058,
                bdram: 0x1200,
                desa_l: 0x1110,
                desa_h: 0x1114
            }
        );
        assert_eq!(DMA_AX.tx[9].idx, 0x107c);
        assert_eq!(DMA_AX.tx[12].idx, 0x1080);
        assert_eq!(DMA_AX.rx[1].desa_l, 0x1108);
        assert_eq!(DMA_AX_V1.tx[0].desa_l, 0x1230);
        assert_eq!(DMA_AX_V1.tx[12].bdram, 0x1328);
        assert_eq!(DMA_AX_V1.rx[0].idx, 0x1218);
        assert_eq!(DMA_BE.tx[12].idx, 0xb130);
        assert_eq!(DMA_BE.tx[12].desa_l, 0xb260);
        assert_eq!(BD_RAM_DUAL[12].unwrap().encode(), 0x3c | 4 << 8 | 1 << 16);
    }

    #[test]
    fn masked_channels_have_no_bd_ram() {
        for c in ALL {
            if let Some(t) = c.pci.bd_ram {
                for ch in TxCh::ALL {
                    if c.pci.rings.tx_dma_ch_mask & (1 << ch.index()) != 0 {
                        assert!(t[ch.index()].is_none(), "{} {ch:?}", c.name);
                    }
                }
            }
        }
    }

    #[test]
    fn firmware_names() {
        let mut b = [0u8; 40];
        assert_eq!(RTL8852B.fw_name(2, &mut b), "rtw89/rtw8852b_fw-2.bin");
        assert_eq!(RTL8852B.fw_name(0, &mut b), "rtw89/rtw8852b_fw.bin");
    }
}
