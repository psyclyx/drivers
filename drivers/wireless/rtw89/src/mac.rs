//! The MAC pieces transport bring-up needs (Linux `mac.c`): the data link
//! engine's download layout (`rtw89_mac_dle_init(RTW89_QTA_DLFW)`), the
//! host flow control's H2C path (`rtw89_mac_hfc_init(rwtdev, true, false,
//! true)`), the WCPU start/stop (`rtw89_mac_enable_cpu_ax()`,
//! `rtw89_mac_disable_cpu_ax()`), the firmware download handshake bits
//! (`rtw89_fw_get_rdy_ax()`, `rtw89_fwdl_check_path_ready_ax()`), the
//! halt-register SER messages (`rtw89_mac_get_err_status()`,
//! `rtw89_mac_set_err_status()`) and the register mailbox
//! (`rtw89_fw_write_h2c_reg()`, `rtw89_fw_read_c2h_reg()`).
//!
//! The full DMAC/CMAC init (`sys_init`, `trx_init`: SCC quotas, HFC
//! channels, scheduler, MPDU processor, security engine, TMAC/RMAC) is
//! the 802.11 MAC's bring-up, not the transport's, and is not here.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use core::fmt;

use hw::{Diag, Mmio, Sleep, wait};

use crate::error::{Error, Fault, Invalid, Unsupported, Wait};
use crate::prog::{Env, Op, field_of};
use crate::regs::{self, bits::*};
use crate::wire::h2c::{REG_MSG_DWORDS, RegMsg};

/// `struct rtw89_dle_size`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DleSize {
    /// Page bytes (64, 128 or 256).
    pub pge_size: u16,
    /// `lnk_pge_num`.
    pub lnk: u16,
    /// `unlnk_pge_num`.
    pub unlnk: u16,
}

/// `struct rtw89_wde_quota` as the four `R_AX_WDE_QTA{0,1,3,4}_CFG` rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WdeQuota {
    /// `hif`, `wcpu`, `pkt_in`, `cpu_io`.
    pub q: [u16; 4],
}

/// `struct rtw89_ple_quota` as the `R_AX_PLE_QTA0..11_CFG` rows
/// (`cma0_tx`, `cma1_tx`, `c2h`, `h2c`, `wcpu`, `mpdu_proc`, `cma0_dma`,
/// `cma1_dma`, `bb_rpt`, `wd_rel`, `cpu_io`, `tx_rpt`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PleQuota {
    /// The rows, in register order.
    pub q: [u16; 12],
}

/// One quota mode's layout (`struct rtw89_dle_mem`) with the chip facts
/// `dle_init` checks it against, and the HFC pre-cost of the same mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DleMem {
    /// `wde_size`.
    pub wde: DleSize,
    /// `ple_size`.
    pub ple: DleSize,
    /// `wde_min_qt`.
    pub wde_min: WdeQuota,
    /// `wde_max_qt`.
    pub wde_max: WdeQuota,
    /// `ple_min_qt`.
    pub ple_min: PleQuota,
    /// `ple_max_qt`.
    pub ple_max: PleQuota,
    /// The SCC mode's `wde_min_qt->wcpu` (`ext_wde_min_qt_wcpu`).
    pub ext_wde_min_wcpu: u16,
    /// Whether `R_AX_PLE_QTA11_CFG` (`tx_rpt`) exists (RTL8852C).
    pub ple_qta11: bool,
    /// `chip->fifo_size`: the layout must use exactly this much.
    pub fifo_size: u32,
    /// `hfc_preccfg_pcie.h2c_prec`.
    pub h2c_prec: u16,
    /// `hfc_preccfg_pcie.h2c_full_cond`.
    pub h2c_full_cond: u8,
}

impl DleMem {
    /// `dle_used_size()`.
    #[must_use]
    pub const fn used_size(&self) -> u32 {
        self.wde.pge_size as u32 * (self.wde.lnk as u32 + self.wde.unlnk as u32)
            + self.ple.pge_size as u32 * (self.ple.lnk as u32 + self.ple.unlnk as u32)
    }

    /// `dle_mix_cfg_ax()`'s `R_AX_WDE_PKTBUF_CFG` from its old value;
    /// `None` for a page size the WDE does not take (256).
    #[must_use]
    pub const fn wde_pktbuf_cfg(&self, cur: u32) -> Option<u32> {
        let sel = match self.wde.pge_size {
            128 => S_AX_PAGE_SEL_128,
            256 => return None,
            _ => S_AX_PAGE_SEL_64,
        };
        Some(
            (cur & !(B_AX_PAGE_SEL_MASK | B_AX_START_BOUND_MASK | B_AX_FREE_PAGE_NUM_MASK))
                | sel
                | ((self.wde.lnk as u32 & 0x1fff) << 16),
        )
    }

    /// `dle_mix_cfg_ax()`'s `R_AX_PLE_PKTBUF_CFG`: the PLE starts where the
    /// WDE ends (`bound` in `DLE_BOUND_UNIT`s); `None` for a 64-byte page.
    #[must_use]
    pub const fn ple_pktbuf_cfg(&self, cur: u32) -> Option<u32> {
        let sel = match self.ple.pge_size {
            128 => S_AX_PAGE_SEL_128,
            256 => S_AX_PAGE_SEL_256,
            _ => return None,
        };
        let bound = (self.wde.lnk as u32 + self.wde.unlnk as u32) * self.wde.pge_size as u32
            / DLE_BOUND_UNIT;
        Some(
            (cur & !(B_AX_PAGE_SEL_MASK | B_AX_START_BOUND_MASK | B_AX_FREE_PAGE_NUM_MASK))
                | sel
                | ((bound & 0x3f) << 8)
                | ((self.ple.lnk as u32 & 0x1fff) << 16),
        )
    }
}

/// A quota register value (`SET_QUOTA_VAL`).
#[inline]
#[must_use]
pub const fn quota(min: u16, max: u16) -> u32 {
    (min as u32 & 0xfff) | ((max as u32 & 0xfff) << 16)
}

const WDE_QT4: WdeQuota = WdeQuota { q: [0; 4] };
const PLE_QT13: PleQuota = PleQuota {
    q: [0, 0, 16, 48, 0, 0, 0, 0, 0, 0, 0, 0],
};

/// RTL8852A `RTW89_QTA_DLFW`: `wde_size4`, `ple_size4`, `wde_qt4`,
/// `ple_qt13`; SCC `wde_qt0.wcpu` 196; `hfc_preccfg_pcie` {2, 40, .., 1, 0}.
pub const DLFW_8852A: DleMem = DleMem {
    wde: DleSize {
        pge_size: 64,
        lnk: 0,
        unlnk: 4096,
    },
    ple: DleSize {
        pge_size: 128,
        lnk: 64,
        unlnk: 1472,
    },
    wde_min: WDE_QT4,
    wde_max: WDE_QT4,
    ple_min: PLE_QT13,
    ple_max: PLE_QT13,
    ext_wde_min_wcpu: 196,
    ple_qta11: false,
    fifo_size: 458_752,
    h2c_prec: 40,
    h2c_full_cond: 0,
};

/// RTL8852B/RTL8851B `RTW89_QTA_DLFW`: `wde_size9`, `ple_size8`;
/// SCC `wde_qt7`/`wde_qt6.wcpu` 48.
pub const DLFW_8852B: DleMem = DleMem {
    wde: DleSize {
        pge_size: 64,
        lnk: 0,
        unlnk: 1024,
    },
    ple: DleSize {
        pge_size: 128,
        lnk: 64,
        unlnk: 960,
    },
    ext_wde_min_wcpu: 48,
    fifo_size: 196_608,
    ..DLFW_8852A
};

/// RTL8852C `RTW89_QTA_DLFW`: `wde_size18`, `ple_size18`, `wde_qt17`,
/// `ple_qt44`/`ple_qt45`; SCC `wde_qt18.wcpu` 60.
pub const DLFW_8852C: DleMem = DleMem {
    wde: DleSize {
        pge_size: 64,
        lnk: 0,
        unlnk: 2048,
    },
    ple: DleSize {
        pge_size: 128,
        lnk: 2544,
        unlnk: 16,
    },
    ple_min: PleQuota {
        q: [0, 0, 16, 256, 0, 0, 0, 0, 0, 0, 0, 0],
    },
    ple_max: PleQuota {
        q: [0, 0, 32, 256, 0, 0, 0, 0, 0, 0, 0, 0],
    },
    ext_wde_min_wcpu: 60,
    ple_qta11: true,
    fifo_size: 458_752,
    ..DLFW_8852A
};

/// `RTW89_FWDL_*` (`enum rtw89_fw_dl_status`).
pub mod fwdl_sts {
    /// `RTW89_FWDL_INITIAL_STATE`.
    pub const INITIAL: u8 = 0;
    /// `RTW89_FWDL_FWDL_ONGOING`.
    pub const ONGOING: u8 = 1;
    /// `RTW89_FWDL_CHECKSUM_FAIL`.
    pub const CHECKSUM_FAIL: u8 = 2;
    /// `RTW89_FWDL_SECURITY_FAIL`.
    pub const SECURITY_FAIL: u8 = 3;
    /// `RTW89_FWDL_CV_NOT_MATCH`.
    pub const CV_NOT_MATCH: u8 = 4;
    /// `RTW89_FWDL_WCPU_FWDL_RDY`.
    pub const WCPU_FWDL_RDY: u8 = 6;
    /// `RTW89_FWDL_WCPU_FW_INIT_RDY`.
    pub const WCPU_FW_INIT_RDY: u8 = 7;

    /// A status the firmware never leaves (`rtw89_fw_check_rdy()`'s error cases).
    #[must_use]
    pub const fn is_failure(s: u8) -> bool {
        matches!(s, CHECKSUM_FAIL | SECURITY_FAIL | CV_NOT_MATCH)
    }
}

/// `MAC_AX_SET_ERR_MAX`: the largest value the driver writes to `HALT_H2C`.
pub const SET_ERR_MAX: u32 = 0x0022;

/// The firmware state Linux prints on an error (`rtw89_fw_st_dbg_dump()`):
/// plain data for the caller's log or crash record.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FwDump {
    /// `R_AX_UDM0`: firmware status.
    pub status: u32,
    /// `R_AX_UDM1`: bad address.
    pub badaddr: u32,
    /// `R_AX_UDM2`: EPC/RA.
    pub epc: u32,
    /// `R_AX_UDM3`: misc.
    pub misc: u32,
    /// `R_AX_HALT_C2H`.
    pub halt_c2h: u32,
    /// `R_AX_WCPU_FW_CTRL`.
    pub fw_ctrl: u32,
}

impl fmt::Display for FwDump {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "FW status {:#x} BADADDR {:#x} EPC/RA {:#x} MISC {:#x} HALT_C2H {:#x} FW_CTRL {:#x}",
            self.status, self.badaddr, self.epc, self.misc, self.halt_c2h, self.fw_ctrl
        )
    }
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    #[inline]
    fn set32(&self, reg: hw::mmio::Reg<u32>, bits: u32) {
        self.regs.write(reg, self.regs.read(reg) | bits);
    }
    #[inline]
    fn clr32(&self, reg: hw::mmio::Reg<u32>, bits: u32) {
        self.regs.write(reg, self.regs.read(reg) & !bits);
    }

    /// `rtw89_mac_check_mac_en_ax(.., RTW89_DMAC_SEL)`: the DMAC is powered.
    fn check_dmac_en(&self) -> Result<(), Error> {
        let v = self.regs.read(regs::DMAC_FUNC_EN);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        if v & (B_AX_MAC_FUNC_EN | B_AX_DMAC_FUNC_EN) != (B_AX_MAC_FUNC_EN | B_AX_DMAC_FUNC_EN) {
            return Err(Invalid::State.into());
        }
        Ok(())
    }

    /// `rtw89_mac_dmac_pre_init()`: `hci_func_en`, `dmac_func_pre_en`, the
    /// download-mode DLE layout, and the HFC H2C path.
    pub(crate) async fn dmac_pre_init(&self) -> Result<(), Error> {
        let chip = self.chip;
        let dle = chip.dle_dlfw.ok_or(Unsupported::Sequence {
            chip: chip.name,
            what: "the download-mode DLE layout",
        })?;
        // linux: rtw89_mac_hci_func_en_ax()
        self.regs.write(regs::DMAC_FUNC_EN, chip.hci_func_en);
        // linux: rtw89_mac_dmac_func_pre_en_ax()
        self.regs.write(regs::DMAC_CLK_EN, chip.dmac_clk_en);
        // linux: rtw89_mac_dle_init(RTW89_QTA_DLFW)
        self.check_dmac_en()?;
        if dle.used_size() != dle.fifo_size {
            return Err(Unsupported::Sequence {
                chip: chip.name,
                what: "a DLE layout that fills the FIFO",
            }
            .into());
        }
        self.clr32(regs::DMAC_FUNC_EN, B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN);
        self.set32(
            regs::DMAC_CLK_EN,
            B_AX_DLE_WDE_CLK_EN | B_AX_DLE_PLE_CLK_EN | chip.dle_clk_extra,
        );
        let wde = dle.wde_pktbuf_cfg(self.regs.read(regs::WDE_PKTBUF_CFG));
        let ple = dle.ple_pktbuf_cfg(self.regs.read(regs::PLE_PKTBUF_CFG));
        let (Some(wde), Some(ple)) = (wde, ple) else {
            return Err(Unsupported::Sequence {
                chip: chip.name,
                what: "this DLE page size",
            }
            .into());
        };
        self.regs.write(regs::WDE_PKTBUF_CFG, wde);
        self.regs.write(regs::PLE_PKTBUF_CFG, ple);
        // linux: wde_quota_cfg_ax(): rows 0, 1 (wcpu, min from the SCC mode), 3, 4
        for (row, i) in [(0usize, 0usize), (1, 1), (3, 2), (4, 3)] {
            let min = if row == 1 {
                dle.ext_wde_min_wcpu
            } else {
                dle.wde_min.q[i]
            };
            self.regs
                .write(regs::WDE_QTA0_CFG.at(row, 4), quota(min, dle.wde_max.q[i]));
        }
        // linux: ple_quota_cfg_ax()
        let rows = if dle.ple_qta11 { 12 } else { 11 };
        for i in 0..rows {
            self.regs.write(
                regs::PLE_QTA0_CFG.at(i, 4),
                quota(dle.ple_min.q[i], dle.ple_max.q[i]),
            );
        }
        self.set32(regs::DMAC_FUNC_EN, B_AX_DLE_WDE_EN | B_AX_DLE_PLE_EN);
        let rdy = field_of(MGN_INI_RDY);
        wait::field(
            self.hal,
            Wait::WdeReady,
            self.regs,
            regs::WDE_INI_STATUS,
            rdy,
            rdy.max(),
            self.t.dle_ready,
        )
        .await?;
        wait::field(
            self.hal,
            Wait::PleReady,
            self.regs,
            regs::PLE_INI_STATUS,
            rdy,
            rdy.max(),
            self.t.dle_ready,
        )
        .await?;
        // linux: rtw89_mac_hfc_init(rtwdev, true, false, true)
        self.check_dmac_en()?;
        self.clr32(regs::HCI_FC_CTRL, B_AX_HCI_FC_EN | B_AX_HCI_FC_CH12_EN);
        self.regs.write(
            regs::CH_PAGE_CTRL,
            (u32::from(dle.h2c_prec) << 16) & B_AX_PREC_PAGE_CH12_MASK,
        );
        let fc = self.regs.read(regs::HCI_FC_CTRL);
        let fc = (fc & !B_AX_HCI_FC_CH12_FULL_COND_MASK)
            | ((u32::from(dle.h2c_full_cond) << 10) & B_AX_HCI_FC_CH12_FULL_COND_MASK);
        self.regs.write(regs::HCI_FC_CTRL, fc);
        let fc = self.regs.read(regs::HCI_FC_CTRL);
        self.regs.write(
            regs::HCI_FC_CTRL,
            (fc & !B_AX_HCI_FC_EN) | B_AX_HCI_FC_CH12_EN,
        );
        Ok(())
    }

    /// `rtw89_mac_ctrl_hci_dma_trx()`.
    pub(crate) fn hci_dma_trx(&self, enable: bool) {
        let reg = hw::mmio::Reg::<u32>::new(self.chip.hci_func_en_addr as usize);
        if enable {
            self.set32(reg, B_AX_HCI_TXDMA_EN | B_AX_HCI_RXDMA_EN);
        } else {
            self.clr32(reg, B_AX_HCI_TXDMA_EN | B_AX_HCI_RXDMA_EN);
        }
    }

    /// `rtw89_mac_disable_cpu_ax()` (with `rtw89_disable_fw_watchdog()`).
    pub(crate) async fn disable_cpu(&self) -> Result<(), Error> {
        self.clr32(regs::PLATFORM_ENABLE, B_AX_WCPU_EN);
        self.clr32(
            regs::WCPU_FW_CTRL,
            B_AX_WCPU_FWDL_EN | B_AX_H2C_PATH_RDY | B_AX_FWDL_PATH_RDY,
        );
        self.clr32(regs::SYS_CLK_CTRL, B_AX_CPU_CLK_EN);
        if self.chip.is_885xb {
            self.clr32(regs::PLATFORM_ENABLE, B_AX_APB_WRAP_EN);
            self.set32(regs::PLATFORM_ENABLE, B_AX_APB_WRAP_EN);
        } else {
            self.run(&[
                Op::MemW32(CPU_LOCAL_BASE_ADDR + R_AX_WDT_CTRL, WDT_CTRL_ALL_DIS),
                Op::MemRmw {
                    addr: CPU_LOCAL_BASE_ADDR + R_AX_WDT_STATUS,
                    set: B_AX_FS_WDT_INT,
                    clr: B_AX_FS_WDT_INT_MSK,
                },
            ])
            .await?;
        }
        self.clr32(regs::PLATFORM_ENABLE, B_AX_PLATFORM_EN);
        self.set32(regs::PLATFORM_ENABLE, B_AX_PLATFORM_EN);
        Ok(())
    }

    /// `rtw89_mac_enable_cpu_ax(rtwdev, boot_reason, dlfw = true)`.
    pub(crate) fn enable_cpu_for_download(&self, boot_reason: u8) -> Result<(), Error> {
        let pe = self.regs.read(regs::PLATFORM_ENABLE);
        if pe == u32::MAX {
            return Err(Error::Gone);
        }
        if pe & B_AX_WCPU_EN != 0 {
            return Err(Fault::CpuRunning.into());
        }
        for r in [
            regs::UDM1,
            regs::UDM2,
            regs::HALT_H2C_CTRL,
            regs::HALT_C2H_CTRL,
            regs::HALT_H2C,
            regs::HALT_C2H,
        ] {
            self.regs.write(r, 0);
        }
        self.set32(regs::SYS_CLK_CTRL, B_AX_CPU_CLK_EN);
        let mut v = self.regs.read(regs::WCPU_FW_CTRL);
        v &=
            !(B_AX_WCPU_FWDL_EN | B_AX_H2C_PATH_RDY | B_AX_FWDL_PATH_RDY | B_AX_WCPU_FWDL_STS_MASK);
        v |= u32::from(fwdl_sts::INITIAL) << B_AX_WCPU_FWDL_STS_SHIFT;
        v |= B_AX_WCPU_FWDL_EN;
        self.regs.write(regs::WCPU_FW_CTRL, v);
        if self.chip.is_885xb {
            let s = self.regs.read(regs::SEC_CTRL);
            self.regs.write(
                regs::SEC_CTRL,
                (s & !B_AX_SEC_IDMEM_SIZE_CONFIG_MASK) | (0x2 << 16),
            );
        }
        let br = self.regs.read(regs::BOOT_REASON);
        self.regs.write(
            regs::BOOT_REASON,
            (br & !B_AX_BOOT_REASON_MASK) | (u16::from(boot_reason) & B_AX_BOOT_REASON_MASK),
        );
        self.set32(regs::PLATFORM_ENABLE, B_AX_WCPU_EN);
        Ok(())
    }

    /// `rtw89_fwdl_check_path_ready_ax()`.
    pub(crate) async fn path_ready(&self, h2c: bool) -> Result<(), Error> {
        let (what, bit) = if h2c {
            (Wait::H2cPathReady, B_AX_H2C_PATH_RDY)
        } else {
            (Wait::FwdlPathReady, B_AX_FWDL_PATH_RDY)
        };
        wait::bit(
            self.hal,
            what,
            self.regs,
            regs::WCPU_FW_CTRL,
            field_of(bit),
            true,
            self.t.path_ready,
        )
        .await?;
        Ok(())
    }

    /// `rtw89_fw_check_rdy()`: the firmware reports `WCPU_FW_INIT_RDY`.
    /// A terminal failure status (checksum, security, cut) ends the wait at
    /// once as [`Fault::Fwdl`]; Linux polls out its full bound first.
    pub(crate) async fn fw_ready(&self) -> Result<(), Error> {
        wait::until(self.hal, Wait::FwReady, self.t.fw_ready, || {
            let raw = self.regs.read(regs::WCPU_FW_CTRL);
            if raw == u32::MAX {
                return Some(Err(Error::Gone));
            }
            let s = ((raw & B_AX_WCPU_FWDL_STS_MASK) >> B_AX_WCPU_FWDL_STS_SHIFT) as u8;
            if s == fwdl_sts::WCPU_FW_INIT_RDY {
                Some(Ok(()))
            } else if fwdl_sts::is_failure(s) {
                Some(Err(Fault::Fwdl(s).into()))
            } else {
                None
            }
        })
        .await?
    }

    /// `rtw89_mac_get_err_status()` (without `SER_POST_RECOVER_DMAC`, which
    /// is a firmware feature this driver does not track): wait for the
    /// firmware's message, read it, clear the flag, fold the scenario codes.
    pub(crate) async fn get_err_status(&self) -> Result<u32, Error> {
        let raw = wait::until(self.hal, Wait::HaltC2h, self.t.halt_c2h, || {
            let v = self.regs.read(regs::HALT_C2H_CTRL);
            (v != 0).then_some(v)
        })
        .await?;
        if raw == u32::MAX {
            return Err(Error::Gone);
        }
        let err = self.regs.read(regs::HALT_C2H);
        self.regs.write(regs::HALT_C2H_CTRL, 0);
        if err == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(crate::ser::fold_scenario(err))
    }

    /// `rtw89_mac_set_err_status()` (without `SER_L1_BY_EVENT`): wait for
    /// the firmware to take the previous message, write `err`, raise the
    /// trigger unless the L1 pre-handshake asked for a silent write.
    pub(crate) async fn set_err_status(&self, err: u32, silent: bool) -> Result<(), Error> {
        if err > SET_ERR_MAX {
            return Err(Invalid::SetErr(err).into());
        }
        let t = field_of(B_AX_HALT_H2C_TRIGGER);
        wait::field(
            self.hal,
            Wait::HaltH2c,
            self.regs,
            regs::HALT_H2C_CTRL,
            field_of(u32::MAX),
            0,
            self.t.halt_h2c,
        )
        .await?;
        self.regs.write(regs::HALT_H2C, err);
        if !silent {
            self.regs.write(regs::HALT_H2C_CTRL, t.mask());
        }
        Ok(())
    }

    /// `rtw89_fw_st_dbg_dump()`'s reads.
    pub(crate) fn fw_dump(&self) -> FwDump {
        FwDump {
            status: self.regs.read(regs::UDM0),
            badaddr: self.regs.read(regs::UDM1),
            epc: self.regs.read(regs::UDM2),
            misc: self.regs.read(regs::UDM3),
            halt_c2h: self.regs.read(regs::HALT_C2H),
            fw_ctrl: self.regs.read(regs::WCPU_FW_CTRL),
        }
    }

    /// `rtw89_fw_write_h2c_reg()`: wait for the mailbox, fill it, count, trigger.
    pub(crate) async fn h2c_reg(&self, msg: &RegMsg, counter: u8) -> Result<(), Error> {
        let ctrl = self.chip.h2c_regs.0 as usize;
        wait::field(
            self.hal,
            Wait::H2cReg,
            self.regs,
            hw::mmio::Reg::<u8>::new(ctrl),
            hw::bits::Field::new(0, 8),
            0,
            self.t.h2c_reg,
        )
        .await?;
        for (i, w) in msg.words.iter().enumerate() {
            self.regs.write(regs::H2CREG_DATA0.at(i, 4), *w);
        }
        // linux: h2c_counter_reg = {R_AX_UDM1 + 1, B_AX_UDM1_HALMAC_H2C_DEQ_CNT_MASK >> 8}
        let at = regs::UDM1.offset + 1;
        let m = (B_AX_UDM1_HALMAC_H2C_DEQ_CNT_MASK >> 8) as u8;
        self.regs
            .write8(at, (self.regs.read8(at) & !m) | (counter & m));
        self.regs.write8(ctrl, B_AX_H2CREG_TRIGGER as u8);
        Ok(())
    }

    /// `rtw89_fw_read_c2h_reg()`: wait for the firmware's mailbox, read it,
    /// release it, count.
    pub(crate) async fn c2h_reg(&self, counter: u8) -> Result<RegMsg, Error> {
        let ctrl = self.chip.h2c_regs.1 as usize;
        wait::until(self.hal, Wait::C2hReg, self.t.c2h_reg, || {
            (self.regs.read8(ctrl) != 0).then_some(())
        })
        .await?;
        let mut words = [0u32; REG_MSG_DWORDS];
        for (i, w) in words.iter_mut().enumerate() {
            *w = self.regs.read(regs::C2HREG_DATA0.at(i, 4));
        }
        if words[0] == u32::MAX {
            return Err(Error::Gone);
        }
        self.regs.write8(ctrl, 0);
        let at = regs::UDM1.offset + 1;
        let m = (B_AX_UDM1_HALMAC_C2H_ENQ_CNT_MASK >> 8) as u8;
        self.regs
            .write8(at, (self.regs.read8(at) & !m) | ((counter << 4) & m));
        Ok(RegMsg::c2h(words))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layouts_fill_the_fifo() {
        for d in [DLFW_8852A, DLFW_8852B, DLFW_8852C] {
            assert_eq!(d.used_size(), d.fifo_size);
            assert!(d.wde_pktbuf_cfg(0).is_some() && d.ple_pktbuf_cfg(0).is_some());
        }
        // 8852B: PLE starts after 1024 * 64 bytes = 8 bound units.
        assert_eq!((DLFW_8852B.ple_pktbuf_cfg(0).unwrap() >> 8) & 0x3f, 8);
        assert_eq!(quota(16, 48), 16 | 48 << 16);
    }
}
