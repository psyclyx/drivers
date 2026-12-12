//! The PCIe DMA block's bring-up and teardown (Linux `pci.c`:
//! `rtw89_pci_ops_mac_pre_init_ax()`, `rtw89_pci_mode_op()`,
//! `rtw89_pci_reset_trx_rings()`, `rtw89_pci_ops_mac_post_init_ax()`,
//! `rtw89_pci_ltr_set()`, `rtw89_pci_ops_deinit()`, the level-1 recovery
//! steps `rtw89_pci_lv1rst_stop_dma_ax()`/`_start_dma_ax()`), with each
//! chip's register tuning as an [`Op`] table.
//!
//! What is not here: `rtw89_pci_ber()` (a DMI-keyed quirk, not a PCI id)
//! and `rtw89_pci_auto_refclk_cal()` (an RTL885xB reference-clock
//! calibration through configuration-space PHY registers).

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use hw::mmio::Reg;
use hw::pci::PciConfig;
use hw::pci::pcie::{ExpCap, PCI_EXP_DEVCTL2};
use hw::{Diag, Mmio, Sleep, wait};

use crate::chip::{RxCh, TxCh};
use crate::error::{Error, Fault, Wait};
use crate::prog::{Cond, Env, Op, PhyGen, field_of};
use crate::regs::{self, bits::*};
use crate::tx::{Channel, RingPlan};

const fn o(r: Reg<u32>) -> u32 {
    r.offset as u32
}

/// `RAC_ANA24`.
const RAC_ANA24: u8 = 0x24;
/// `B_AX_DEGLITCH`.
const B_AX_DEGLITCH: u16 = 0xf << 8;
/// `RAC_ANA26`.
const RAC_ANA26: u8 = 0x26;
/// `B_AX_RXEN`.
const B_AX_RXEN: u16 = 0x3 << 14;
/// `RAC_REG_REV2`.
const RAC_REG_REV2: u8 = 0x1b;
/// `BAC_CMU_EN_DLY_MASK`.
const BAC_CMU_EN_DLY_MASK: u16 = 0xf << 12;
/// `PCIE_DPHY_DLY_25US`.
const PCIE_DPHY_DLY_25US: u16 = 0x1;
/// `RAC_REG_FLD_0`.
const RAC_REG_FLD_0: u8 = 0x1d;
/// `BAC_AUTOK_N_MASK`.
const BAC_AUTOK_N_MASK: u16 = 0x3 << 2;
/// `PCIE_AUTOK_4`.
const PCIE_AUTOK_4: u16 = 0x3;
/// `MAC_AX_LBC_TMR_2MS`.
const LBC_TMR_2MS: u32 = 8;

/// RTL8852A's `rtw89_pci_ops_mac_pre_init_ax()` tuning, in Linux's order:
/// `rxdma_prefth`, `l1off_pwroff`, `deglitch_setting`, `l2_rxen_lat`,
/// `aphy_pwrcut`, `hci_ldo`, `power_wake_ax(true)`, `set_sic`, `set_lbc`,
/// `set_dbg`, `set_keep_reg`.
pub const PRE_INIT_8852A: &[Op] = &[
    Op::Set32(o(regs::PCIE_INIT_CFG1), B_AX_DIS_RXDMA_PRE),
    Op::Clr32(o(regs::PCIE_PS_CTRL), B_AX_L1OFF_PWR_OFF_EN),
    Op::MdioClr {
        addr: RAC_ANA24,
        mask: B_AX_DEGLITCH,
        phy: PhyGen::Gen1,
    },
    Op::MdioClr {
        addr: RAC_ANA24,
        mask: B_AX_DEGLITCH,
        phy: PhyGen::Gen2,
    },
    Op::MdioClr {
        addr: RAC_ANA26,
        mask: B_AX_RXEN,
        phy: PhyGen::Gen1,
    },
    Op::MdioClr {
        addr: RAC_ANA26,
        mask: B_AX_RXEN,
        phy: PhyGen::Gen2,
    },
    Op::Clr32(o(regs::SYS_PW_CTRL), B_AX_PSUS_OFF_CAPC_EN),
    Op::Set32(o(regs::SYS_SDIO_CTRL), B_AX_PCIE_DIS_L2_CTRL_LDO_HCI),
    Op::Clr32(o(regs::SYS_SDIO_CTRL), B_AX_PCIE_DIS_WLSUS_AFT_PDN),
    Op::Set32(o(regs::HCI_OPT_CTRL), BIT_WAKE_CTRL),
    Op::Clr32(o(regs::PCIE_EXP_CTRL), B_AX_SIC_EN_FORCE_CLKREQ),
    Op::Mask32(o(regs::LBC_WATCHDOG), B_AX_LBC_TIMER, LBC_TMR_2MS),
    Op::Set32(o(regs::LBC_WATCHDOG), B_AX_LBC_FLAG | B_AX_LBC_EN),
    Op::Set32(
        o(regs::PCIE_DBG_CTRL),
        B_AX_ASFF_FULL_NO_STK | B_AX_EN_STUCK_DBG,
    ),
    Op::Mask32(
        o(regs::PCIE_EXP_CTRL),
        B_AX_EN_STUCK_DBG | B_AX_ASFF_FULL_NO_STK,
        B_AX_EN_STUCK_DBG,
    ),
    Op::Set32(o(regs::PCIE_EXP_CTRL), B_AX_EN_CHKDSC_NO_RX_STUCK),
    Op::Set32(
        o(regs::PCIE_INIT_CFG1),
        B_AX_PCIE_TXRST_KEEP_REG | B_AX_PCIE_RXRST_KEEP_REG,
    ),
];

/// RTL8852B/RTL8851B (`rtw89_is_rtl885xb()`): `l1off_pwroff`,
/// `aphy_pwrcut`, `hci_ldo`, `dphy_delay`, `autok_x`, `power_wake_ax`,
/// `set_sic`, `set_lbc`, `set_dbg`, `set_keep_reg`.
pub const PRE_INIT_885XB: &[Op] = &[
    Op::Clr32(o(regs::PCIE_PS_CTRL), B_AX_L1OFF_PWR_OFF_EN),
    Op::Clr32(o(regs::SYS_PW_CTRL), B_AX_PSUS_OFF_CAPC_EN),
    Op::Set32(o(regs::SYS_SDIO_CTRL), B_AX_PCIE_DIS_L2_CTRL_LDO_HCI),
    Op::Clr32(o(regs::SYS_SDIO_CTRL), B_AX_PCIE_DIS_WLSUS_AFT_PDN),
    Op::MdioMask {
        addr: RAC_REG_REV2,
        mask: BAC_CMU_EN_DLY_MASK,
        val: PCIE_DPHY_DLY_25US,
        phy: PhyGen::Gen1,
    },
    Op::MdioMask {
        addr: RAC_REG_FLD_0,
        mask: BAC_AUTOK_N_MASK,
        val: PCIE_AUTOK_4,
        phy: PhyGen::Gen1,
    },
    Op::Set32(o(regs::HCI_OPT_CTRL), BIT_WAKE_CTRL),
    Op::Clr32(o(regs::PCIE_EXP_CTRL), B_AX_SIC_EN_FORCE_CLKREQ),
    Op::Mask32(o(regs::LBC_WATCHDOG), B_AX_LBC_TIMER, LBC_TMR_2MS),
    Op::Set32(o(regs::LBC_WATCHDOG), B_AX_LBC_FLAG | B_AX_LBC_EN),
    Op::Set32(
        o(regs::PCIE_DBG_CTRL),
        B_AX_ASFF_FULL_NO_STK | B_AX_EN_STUCK_DBG,
    ),
    Op::Mask32(
        o(regs::PCIE_EXP_CTRL),
        B_AX_EN_STUCK_DBG | B_AX_ASFF_FULL_NO_STK,
        B_AX_EN_STUCK_DBG,
    ),
    Op::Set32(
        o(regs::PCIE_INIT_CFG1),
        B_AX_PCIE_TXRST_KEEP_REG | B_AX_PCIE_RXRST_KEEP_REG,
    ),
];

/// `R_RAC_DIRECT_OFFSET_G1/G2 + RAC_ANA24 * RAC_MULT`.
const RAC_DIRECT_G1_ANA24: u32 = 0x3800 + 0x24 * 2;
const RAC_DIRECT_G2_ANA24: u32 = 0x3880 + 0x24 * 2;
/// `R_AX_PCIE_BG_CLR`.
const PCIE_BG_CLR: u32 = 0x303c;
/// `B_AX_BG_CLR_ASYNC_M3`.
const B_AX_BG_CLR_ASYNC_M3: u32 = 1 << 4;
/// `B_AX_PCIE_FORCE_PWR_NGAT`.
const B_AX_PCIE_FORCE_PWR_NGAT: u32 = 1 << 13;
/// `R_AX_PCIE_PS_CTRL_V1`.
const PCIE_PS_CTRL_V1: u32 = 0x3008;
/// `MAC_AX_IO_RCY_ANA_TMR_6MS`.
const IO_RCY_TMR_6MS: u32 = 72000;

/// RTL8852C: `deglitch_setting` (direct PHY offsets), `hci_ldo`,
/// `power_wake_ax`, `autoload_hang`, `l12_vmain` and `gen2_force_ib` on a
/// CAV part, `l1_ent_lat`, `wd_exit_l1`, `set_io_rcy`.
pub const PRE_INIT_8852C: &[Op] = &[
    Op::Clr16(RAC_DIRECT_G1_ANA24, B_AX_DEGLITCH),
    Op::Clr16(RAC_DIRECT_G2_ANA24, B_AX_DEGLITCH),
    Op::Clr32(o(regs::SYS_SDIO_CTRL), B_AX_PCIE_DIS_L2_CTRL_LDO_HCI),
    Op::Set32(o(regs::HCI_OPT_CTRL), BIT_WAKE_CTRL),
    Op::Set32(PCIE_BG_CLR, B_AX_BG_CLR_ASYNC_M3),
    Op::Clr32(PCIE_BG_CLR, B_AX_BG_CLR_ASYNC_M3),
    Op::If(
        Cond::Cv(1 << crate::power::CHIP_CAV),
        &[
            Op::Set32(o(regs::SYS_SDIO_CTRL), B_AX_PCIE_FORCE_PWR_NGAT),
            Op::Set32(o(regs::PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
            Op::Set32(o(regs::HCI_BG_CTRL), B_AX_BG_CLR_ASYNC_M3),
            Op::Clr32(o(regs::PMC_DBG_CTRL2), B_AX_SYSON_DIS_PMCR_AX_WRMSK),
        ],
    ),
    Op::Clr32(PCIE_PS_CTRL_V1, 1 << 2),
    Op::Set32(PCIE_PS_CTRL_V1, 1 << 6),
    Op::W32(0x3104, IO_RCY_TMR_6MS),
    Op::W32(0x3110, IO_RCY_TMR_6MS),
    Op::W32(0x311c, IO_RCY_TMR_6MS),
    Op::Set32(0x3100, 1 << 3),
    Op::Set32(0x310c, 1 << 3),
    Op::Set32(0x3118, 1 << 3),
    Op::Clr32(0x3124, 1 << 3),
];

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    #[inline]
    fn r32(&self, a: u32) -> u32 {
        self.regs.read32(a as usize)
    }
    #[inline]
    fn w32(&self, a: u32, v: u32) {
        self.regs.write32(a as usize, v);
    }
    #[inline]
    fn set(&self, a: u32, b: u32) {
        self.w32(a, self.r32(a) | b);
    }
    #[inline]
    fn clr(&self, a: u32, b: u32) {
        self.w32(a, self.r32(a) & !b);
    }
    #[inline]
    fn mask(&self, a: u32, m: u32, v: u32) {
        self.w32(a, (self.r32(a) & !m) | ((v << m.trailing_zeros()) & m));
    }

    /// `rtw89_pci_ctrl_dma_all()`: PCIe IO and the TX/RX HCI DMA on or off.
    pub(crate) fn ctrl_dma_all(&self, enable: bool) {
        let p = self.chip.pci;
        if enable {
            self.clr(p.dma_io_stop.reg, p.dma_io_stop.mask);
            self.set(p.init_cfg_reg, p.rxhci_en_bit | p.txhci_en_bit);
        } else {
            self.set(p.dma_io_stop.reg, p.dma_io_stop.mask);
            self.clr(p.init_cfg_reg, p.rxhci_en_bit | p.txhci_en_bit);
        }
    }

    /// `rtw89_pci_ctrl_txdma_ch_ax()`.
    pub(crate) fn ctrl_txdma_ch(&self, enable: bool) {
        let p = self.chip.pci;
        let f = |rb: crate::chip::RegBits| {
            if rb.reg == 0 {
                return;
            }
            if enable {
                self.clr(rb.reg, rb.mask);
            } else {
                self.set(rb.reg, rb.mask);
            }
        };
        f(p.dma_stop1);
        f(p.dma_stop2);
    }

    /// `rtw89_pci_ctrl_txdma_fw_ch_ax()`.
    pub(crate) fn ctrl_txdma_fw_ch(&self, enable: bool) {
        let r = self.chip.pci.dma_stop1.reg;
        if enable {
            self.clr(r, B_AX_STOP_CH12);
        } else {
            self.set(r, B_AX_STOP_CH12);
        }
    }

    /// `rtw89_pci_clr_idx_all_ax()`.
    pub(crate) fn clr_idx_all(&self) {
        let p = self.chip.pci;
        self.set(o(regs::TXBD_RWPTR_CLR1), p.txbd_clr1);
        if p.txbd_rwptr_clr2_reg != 0 {
            self.set(p.txbd_rwptr_clr2_reg, B_AX_CLR_CH10_IDX | B_AX_CLR_CH11_IDX);
        }
        self.set(p.rxbd_rwptr_clr_reg, B_AX_CLR_RXQ_IDX | B_AX_CLR_RPQ_IDX);
    }

    async fn poll_clear(
        &self,
        what: Wait,
        reg: u32,
        mask: u32,
        bound: hw::Bound,
    ) -> Result<(), Error> {
        wait::until(self.hal, what, bound, || {
            let v = self.r32(reg);
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v & mask == 0).then_some(Ok(()))
        })
        .await?
    }

    /// `rtw89_pci_poll_dma_all_idle()`: the TX channels (busy1, busy2) then
    /// RXQ/RPQ (busy3) idle.
    pub(crate) async fn poll_dma_all_idle(&self) -> Result<(), Error> {
        let p = self.chip.pci;
        self.poll_clear(
            Wait::TxDmaIdle,
            p.dma_busy1.reg,
            p.dma_busy1.mask,
            self.t.dma_idle,
        )
        .await?;
        if p.dma_busy2_reg != 0 {
            self.poll_clear(
                Wait::TxDmaIdle,
                p.dma_busy2_reg,
                B_AX_CH10_BUSY | B_AX_CH11_BUSY,
                self.t.dma_idle,
            )
            .await?;
        }
        self.poll_clear(
            Wait::RxDmaIdle,
            p.dma_busy3_reg,
            B_AX_RXQ_BUSY | B_AX_RPQ_BUSY,
            self.t.dma_idle,
        )
        .await
    }

    /// `rtw89_pci_mode_op()`.
    pub(crate) fn mode_op(&self) {
        let p = self.chip.pci;
        let m = &p.mode;
        if m.trunc_on_cv == Some(self.facts.cv) {
            self.set(o(regs::PCIE_INIT_CFG1), B_AX_TX_TRUNC_MODE);
            self.set(o(regs::PCIE_INIT_CFG1), B_AX_RX_TRUNC_MODE);
        }
        // MAC_AX_RXBD_PKT
        self.clr(p.init_cfg_reg, p.rxbd_mode_bit);
        if let Some((reg, txm, rxm)) = m.burst {
            self.mask(reg, txm, m.tx_burst);
            self.mask(reg, rxm, m.rx_burst);
        }
        if m.latency_control {
            self.set(o(regs::PCIE_INIT_CFG1), B_AX_LATENCY_CONTROL);
        }
        if p.exp_ctrl_reg != 0 {
            self.mask(p.exp_ctrl_reg, p.max_tag_num_mask, m.multi_tag_num);
        }
        if let Some((reg, idle, act)) = m.wd_itvl {
            self.mask(reg, idle, m.wd_dma_idle_intvl);
            self.mask(reg, act, m.wd_dma_act_intvl);
        }
        // MAC_AX_BD_TRUNC
        self.set(
            o(regs::TX_ADDRESS_INFO_MODE_SETTING),
            B_AX_HOST_ADDR_INFO_8B_SEL,
        );
        self.clr(o(regs::PKTIN_SETTING), B_AX_WD_ADDR_INFO_LENGTH);
    }

    /// The register half of `rtw89_pci_reset_trx_rings()` for the rings in
    /// `plans`: length, BD RAM share, base address (and the host index of
    /// an RX ring on an `rx_ring_eq_is_full` chip). Channels the chip masks
    /// are skipped as in Linux.
    pub(crate) fn program_rings(&self, plans: &[RingPlan]) {
        let p = self.chip.pci;
        for plan in plans {
            let (a, bdram) = match plan.ch {
                Channel::Tx(ch) => {
                    if p.rings.tx_dma_ch_mask & (1 << ch.index()) != 0 {
                        continue;
                    }
                    (&p.dma.tx[ch.index()], p.bd_ram.and_then(|t| t[ch.index()]))
                }
                Channel::Rx(ch) => (&p.dma.rx[ch as usize], None),
            };
            self.regs.write16(a.num as usize, plan.len);
            if let (true, Some(b)) = (a.bdram != 0, bdram) {
                self.w32(a.bdram, b.encode());
            }
            if a.desa_l != 0 {
                self.w32(a.desa_l, plan.addr.0 as u32);
                self.w32(a.desa_l + 4, (plan.addr.0 >> 32) as u32);
            }
            if matches!(plan.ch, Channel::Rx(_)) && p.rings.rx_ring_eq_is_full {
                self.regs.write16(a.idx as usize, plan.wp);
            }
        }
    }

    /// `rtw89_pci_rst_bdram_ax()`.
    pub(crate) async fn rst_bdram(&self) -> Result<(), Error> {
        self.set(o(regs::PCIE_INIT_CFG1), B_AX_RST_BDRAM);
        wait::bit(
            self.hal,
            Wait::BdramReset,
            self.regs,
            regs::PCIE_INIT_CFG1,
            field_of(B_AX_RST_BDRAM),
            false,
            self.t.bdram_reset,
        )
        .await?;
        Ok(())
    }

    /// `rtw89_pci_ops_mac_pre_init_ax()`: the chip's tuning program, stop
    /// all DMA, wait for idle, clear the indexes, the mode, program the
    /// rings, reset the BD RAM, and restart DMA with only the FWCMD channel
    /// open (for the firmware download).
    pub(crate) async fn pcie_pre_init(&self, plans: &[RingPlan]) -> Result<(), Error> {
        let p = self.chip.pci;
        self.run(p.pre_init).await?;
        self.set(p.dma_stop1.reg, B_AX_STOP_WPDMA);
        self.ctrl_dma_all(false);
        self.poll_dma_all_idle().await?;
        self.clr_idx_all();
        self.mode_op();
        self.program_rings(plans);
        self.rst_bdram().await?;
        self.ctrl_txdma_ch(false);
        self.ctrl_txdma_fw_ch(true);
        self.ctrl_dma_all(true);
        Ok(())
    }

    /// `rtw89_pci_ltr_set(rtwdev, en)` (the first AX form): nothing unless
    /// the link partner enabled LTR; the LTR registers must not read as an
    /// error pattern.
    pub(crate) fn ltr_set<C: PciConfig + ?Sized>(&self, pci: &C, en: bool) -> Result<(), Error> {
        if !en || !self.chip.pci.ltr_v0 {
            return Ok(());
        }
        let Some(exp) = ExpCap::find(pci) else {
            return Ok(());
        };
        // PCI_EXP_DEVCTL2_LTR_EN
        if exp.read16(pci, PCI_EXP_DEVCTL2) & (1 << 10) == 0 {
            return Ok(());
        }
        for r in [
            regs::LTR_CTRL_0,
            regs::LTR_CTRL_1,
            regs::LTR_IDLE_LATENCY,
            regs::LTR_ACTIVE_LATENCY,
        ] {
            let v = self.regs.read(r);
            if v == u32::MAX {
                return Err(Error::Gone);
            }
            if v == 0xeaea_eaea {
                return Err(Fault::LtrRegister(v).into());
            }
        }
        let c0 = o(regs::LTR_CTRL_0);
        self.set(c0, B_AX_LTR_HW_EN | B_AX_LTR_EN | B_AX_LTR_WD_NOEMP_CHK);
        self.mask(c0, B_AX_LTR_SPACE_IDX_MASK, PCI_LTR_SPC_500US);
        self.mask(c0, B_AX_LTR_IDLE_TIMER_IDX_MASK, PCI_LTR_IDLE_TIMER_3_2MS);
        let c1 = o(regs::LTR_CTRL_1);
        self.mask(c1, B_AX_LTR_RX0_TH_MASK, 0x28);
        self.mask(c1, B_AX_LTR_RX1_TH_MASK, 0x28);
        self.regs.write(regs::LTR_IDLE_LATENCY, 0x9003_9003);
        self.regs.write(regs::LTR_ACTIVE_LATENCY, 0x880b_880b);
        Ok(())
    }

    /// `rtw89_pci_ops_mac_post_init_ax()`: LTR, address-info mode, every TX
    /// channel's DMA on, PCIe IO released.
    pub(crate) fn pcie_post_init<C: PciConfig + ?Sized>(&self, pci: &C) -> Result<(), Error> {
        let p = self.chip.pci;
        self.ltr_set(pci, true)?;
        if p.ltr_sw_trigger {
            self.set(o(regs::LTR_CTRL_0), B_AX_APP_LTR_ACT);
        }
        if p.post_init_8b_sel {
            self.set(
                o(regs::TX_ADDRESS_INFO_MODE_SETTING),
                B_AX_HOST_ADDR_INFO_8B_SEL,
            );
            self.clr(o(regs::PKTIN_SETTING), B_AX_WD_ADDR_INFO_LENGTH);
        }
        self.ctrl_txdma_ch(true);
        self.clr(p.dma_stop1.reg, B_AX_STOP_WPDMA | B_AX_STOP_PCIEIO);
        Ok(())
    }

    /// `rtw89_pci_ops_deinit()`: power wake off, (RTL8852A) LTR idle
    /// trigger, all DMA off, indexes cleared.
    pub(crate) fn pcie_deinit(&self) {
        self.clr(o(regs::HCI_OPT_CTRL), BIT_WAKE_CTRL);
        if self.chip.pci.ltr_sw_trigger {
            self.set(o(regs::LTR_CTRL_0), B_AX_APP_LTR_IDLE);
        }
        self.ctrl_dma_all(false);
        self.clr_idx_all();
    }

    /// `rtw89_pci_lv1rst_stop_dma_ax()`: SER level 1, step 1. If IO does
    /// not go idle, the stuck direction's HCI DMA is cycled and the wait
    /// repeated once, as in Linux.
    pub(crate) async fn lv1_stop_dma(&self) -> Result<(), Error> {
        if !self.chip.pci.lv1_dma {
            return Ok(());
        }
        self.ctrl_dma_all(false);
        let busy = B_AX_PCIEIO_BUSY | B_AX_PCIEIO_TX_BUSY | B_AX_PCIEIO_RX_BUSY;
        if self
            .poll_clear(Wait::IoIdle, o(regs::PCIE_DMA_BUSY1), busy, self.t.io_idle)
            .await
            .is_ok()
        {
            return Ok(());
        }
        let flag = self.r32(o(regs::DBG_ERR_FLAG));
        let hci = Reg::<u32>::new(self.chip.hci_func_en_addr as usize).offset as u32;
        if flag & (B_AX_TX_STUCK | B_AX_PCIE_TXBD_LEN0) != 0 {
            self.clr(hci, B_AX_HCI_TXDMA_EN);
        }
        if flag & B_AX_RX_STUCK != 0 {
            self.clr(hci, B_AX_HCI_RXDMA_EN);
        }
        self.hci_dma_trx(true);
        self.poll_clear(Wait::IoIdle, o(regs::PCIE_DMA_BUSY1), busy, self.t.io_idle)
            .await
    }

    /// `rtw89_pci_lv1rst_start_dma_ax()`: SER level 1, step 2.
    pub(crate) async fn lv1_start_dma(&self) -> Result<(), Error> {
        if !self.chip.pci.lv1_dma {
            return Ok(());
        }
        self.hci_dma_trx(false);
        self.hci_dma_trx(true);
        self.clr_idx_all();
        self.rst_bdram().await?;
        self.ctrl_dma_all(true);
        Ok(())
    }
}

/// Which rings a full set has (every unmasked TX channel, both RX).
pub fn channels(chip: &crate::chip::ChipInfo) -> impl Iterator<Item = Channel> + '_ {
    TxCh::ALL
        .into_iter()
        .filter(|c| chip.pci.rings.tx_dma_ch_mask & (1 << c.index()) == 0)
        .map(Channel::Tx)
        .chain([Channel::Rx(RxCh::Rxq), Channel::Rx(RxCh::Rpq)])
}
