//! The MAC-side register sequences the transport owns (Linux `mac.c`:
//! `rtw_mac_pre_system_cfg()`, `rtw_mac_power_switch()`,
//! `__rtw_mac_init_system_cfg()`/`_legacy()`, `txdma_queue_mapping()`,
//! `priority_queue_cfg()`, `init_h2c()`, `rtw_drv_info_cfg()`,
//! `__rtw_mac_flush_prio_queue()`; `efuse.c`
//! `rtw_dump_physical_efuse_map()`; `util.c` `ltecoex_read_reg()`,
//! `ltecoex_reg_write()`; `pci.c` `rtw_pci_interface_cfg()`), as methods
//! of [`Env`]. The [`Controller`](crate::ctrl::Controller) sequences them.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use core::time::Duration;
use hw::bits::Field;
use hw::{Diag, Mmio, Sleep, log, wait};

use crate::error::{Error, Fault, Wait};
use crate::fifo::{self, C2H_PKT_BUF, FifoLayout, REPORT_BUF};
use crate::power::Env;
use crate::regs::{self, bits::*};

/// What `rtw_mac_power_switch()` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Switch {
    /// The sequence ran.
    Done,
    /// `-EALREADY`: the MAC was already in the requested state.
    Already,
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    pub(crate) fn set8(&self, at: usize, b: u8) {
        self.regs.write8(at, self.regs.read8(at) | b);
    }
    pub(crate) fn clr8(&self, at: usize, b: u8) {
        self.regs.write8(at, self.regs.read8(at) & !b);
    }
    pub(crate) fn set16(&self, at: usize, b: u16) {
        self.regs.write16(at, self.regs.read16(at) | b);
    }
    pub(crate) fn clr16(&self, at: usize, b: u16) {
        self.regs.write16(at, self.regs.read16(at) & !b);
    }
    pub(crate) fn set32(&self, at: usize, b: u32) {
        self.regs.write32(at, self.regs.read32(at) | b);
    }
    pub(crate) fn clr32(&self, at: usize, b: u32) {
        self.regs.write32(at, self.regs.read32(at) & !b);
    }
    /// `rtw_write32_mask()`.
    pub(crate) fn mask32(&self, at: usize, mask: u32, v: u32) {
        let cur = self.regs.read32(at);
        self.regs
            .write32(at, (cur & !mask) | ((v << mask.trailing_zeros()) & mask));
    }

    /// `check_hw_ready(addr, mask, target)`: within [`Timeouts::hw_ready`](crate::ctrl::Timeouts::hw_ready).
    pub(crate) async fn hw_ready(
        &self,
        what: Wait,
        at: usize,
        mask: u32,
        target: u32,
    ) -> Result<u32, Error> {
        if super::power::contiguous32(mask) {
            let f = Field::<u32>::new(
                mask.trailing_zeros(),
                32 - mask.leading_zeros() - mask.trailing_zeros(),
            );
            let want = (target & mask) >> f.shift;
            return Ok(wait::field(
                self.hal,
                what,
                self.regs,
                hw::Reg::<u32>::new(at),
                f,
                want,
                self.t.hw_ready,
            )
            .await?);
        }
        // A mask with holes (`FW_READY_MASK`): compare the masked value.
        let r = self.regs;
        wait::until(self.hal, what, self.t.hw_ready, || {
            let v = r.read32(at);
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v & mask == target & mask).then_some(Ok(v))
        })
        .await?
    }

    /// `rtw_mac_pre_system_cfg()` (PCIe).
    pub(crate) fn pre_system_cfg(&self) {
        let r = self.regs;
        r.write8(regs::RSV_CTRL.offset, 0);
        if !self.chip.is_3081() {
            let sel = if r.read(regs::SYS_CFG1) & BIT_LDO != 0 {
                LDO_SEL
            } else {
                SPS_SEL
            };
            r.write(regs::LDO_SWR_CTRL, sel);
            return;
        }
        self.set32(regs::HCI_OPT_CTRL.offset, BIT_USB_SUS_DIS);
        // config PIN Mux
        self.set32(
            regs::PAD_CTRL1.offset,
            BIT_PAPE_WLBT_SEL | BIT_LNAON_WLBT_SEL,
        );
        self.clr32(regs::LED_CFG.offset, BIT_PAPE_SEL_EN | BIT_LNAON_SEL_EN);
        self.set32(regs::GPIO_MUXCFG.offset, BIT_WLRFE_4_5_EN);
        // disable BB/RF
        self.clr8(
            regs::SYS_FUNC_EN.offset,
            (BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST) as u8,
        );
        self.clr8(
            regs::RF_CTRL.offset,
            BIT_RF_SDM_RSTB | BIT_RF_RSTB | BIT_RF_EN,
        );
        self.clr32(regs::WLRF1.offset, BIT_WLRF1_BBRF_EN);
    }

    /// `rtw_mac_power_switch()`: wake a resident firmware (3081), decide
    /// from `REG_CR` whether the MAC is on, and run the chip's sequence.
    pub(crate) async fn power_switch(&self, on: bool) -> Result<Switch, Error> {
        let r = self.regs;
        if self.chip.is_3081() {
            let rpwm = r.read(regs::PCIE_HRPWM);
            // Check FW still exist or not
            if r.read16(regs::MCUFW_CTRL.offset) == FW_STILL_RESIDENT {
                r.write(regs::PCIE_HRPWM, (rpwm ^ BIT_RPWM_TOGGLE) & BIT_RPWM_TOGGLE);
            }
        }
        let cr = r.read8(regs::CR.offset);
        if cr == 0xff && r.read(regs::SYS_CFG1) == u32::MAX {
            return Err(Error::Gone);
        }
        let cur = cr != CR_POWERED_OFF;
        if on == cur {
            return Ok(Switch::Already);
        }
        let seq = if on {
            self.chip.pwr_on
        } else {
            self.chip.pwr_off
        };
        self.run_power_seq(seq).await?;
        // A sequence ending in read-modify-writes cannot tell a departed
        // device from a register that reads 0xff: look once (Linux does not).
        if r.read(regs::SYS_CFG1) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(Switch::Done)
    }

    /// `__rtw_mac_init_system_cfg()` / `_legacy()`.
    pub(crate) async fn init_system_cfg(&self, settle: Duration) {
        let r = self.regs;
        if !self.chip.is_3081() {
            r.write8(regs::CR.offset, 0xff);
            self.hal.sleep(settle).await;
            r.write(regs::HWSEQ_CTRL, 0x7f);
            self.hal.sleep(settle).await;
            // linux: BIT_WAKEPAD_EN in REG_SYS_CLKR
            self.set8(regs::SYS_CLKR.offset, 1 << 3);
            self.clr16(regs::GPIO_MUXCFG.offset, BIT_EN_SIC);
            r.write16(regs::CR.offset, 0x2ff);
            return;
        }
        self.set32(regs::CPU_DMEM_CON.offset, BIT_WL_PLATFORM_RST | BIT_DDMA_EN);
        self.set8(regs::SYS_FUNC_EN.offset + 1, self.chip.sys_func_en);
        let v = (r.read8(regs::CR_EXT.offset + 3) & 0xf0) | 0x0c;
        r.write8(regs::CR_EXT.offset + 3, v);
        // disable boot-from-flash for driver's DL FW
        let tmp = r.read(regs::MCUFW_CTRL);
        if tmp & BIT_BOOT_FSPI_EN != 0 {
            r.write(regs::MCUFW_CTRL, tmp & !BIT_BOOT_FSPI_EN);
            self.clr32(regs::GPIO_MUXCFG.offset, BIT_FSPI_EN);
        }
    }

    /// `wlan_cpu_enable()`.
    pub(crate) fn wlan_cpu_enable(&self, on: bool) {
        let iof = regs::RSV_CTRL.offset + 1;
        let fen = regs::SYS_FUNC_EN.offset + 1;
        if on {
            self.set8(iof, BIT_WLMCU_IOIF);
            self.set8(fen, BIT_FEN_CPUEN);
        } else {
            self.clr8(fen, BIT_FEN_CPUEN);
            self.clr8(iof, BIT_WLMCU_IOIF);
        }
    }

    /// `ltecoex_read_reg()`.
    pub(crate) async fn ltecoex_read(&self, offset: u16) -> Result<u32, Error> {
        self.hw_ready(
            Wait::LteCoex,
            regs::LTECOEX_CTRL.offset,
            LTECOEX_READY,
            LTECOEX_READY,
        )
        .await?;
        self.regs
            .write(regs::LTECOEX_CTRL, 0x800f_0000 | u32::from(offset));
        Ok(self.regs.read(regs::LTECOEX_RDATA))
    }

    /// `ltecoex_reg_write()`.
    pub(crate) async fn ltecoex_write(&self, offset: u16, v: u32) -> Result<(), Error> {
        self.hw_ready(
            Wait::LteCoex,
            regs::LTECOEX_CTRL.offset,
            LTECOEX_READY,
            LTECOEX_READY,
        )
        .await?;
        self.regs.write(regs::LTECOEX_WDATA, v);
        self.regs
            .write(regs::LTECOEX_CTRL, 0xc00f_0000 | u32::from(offset));
        Ok(())
    }

    /// `txdma_queue_mapping()` (PCIe row).
    pub(crate) fn txdma_queue_mapping(&self) {
        let r = self.regs;
        r.write(regs::TXDMA_PQ_MAP, fifo::pq_map(&self.chip.rqpn));
        r.write8(regs::CR.offset, 0);
        r.write8(regs::CR.offset, MAC_TRX_ENABLE as u8);
        if self.chip.is_3081() {
            r.write(regs::H2CQ_CSR, BIT_H2CQ_FULL);
        }
    }

    /// `priority_queue_cfg()`: the page counts and boundaries, then the
    /// link-list table's self-initialisation.
    pub(crate) async fn priority_queue_cfg(&self, l: &FifoLayout) -> Result<(), Error> {
        let r = self.regs;
        let pg = self.chip.page_table;
        let pubq = l.pubq(&pg).ok_or(Fault::FifoLayout)?;
        let b = l.rsvd_boundary;
        let rxff = self.chip.rxff_size;
        if !self.chip.is_3081() {
            r.write(regs::RQPN_NPQ, fifo::rqpn_ne(pg.nq, pg.exq));
            r.write(regs::RQPN, fifo::rqpn_hlp(pg.hq, pg.lq, pubq));
            r.write8(regs::TRXFF_BNDY.offset, b as u8);
            r.write16(regs::TRXFF_BNDY.offset + 2, (rxff - REPORT_BUF - 1) as u16);
            r.write8(regs::DWBCN0_CTRL.offset + 1, b as u8);
            r.write(regs::BCNQ_BDNY, b as u8);
            r.write(regs::MGQ_BDNY, b as u8);
            r.write(regs::WMAC_LBK_BF_HD, b as u8);
            self.set32(regs::AUTO_LLT.offset, BIT_AUTO_INIT_LLT);
            self.hw_ready(Wait::Llt, regs::AUTO_LLT.offset, BIT_AUTO_INIT_LLT, 0)
                .await?;
            return Ok(());
        }
        for (n, v) in [(1, pg.hq), (2, pg.lq), (3, pg.nq), (4, pg.exq), (5, pubq)] {
            r.write16(regs::fifopage_info(n).offset, v);
        }
        self.set32(regs::RQPN_CTRL_2.offset, BIT_LD_RQPN);
        r.write16(regs::FIFOPAGE_CTRL_2.offset, b);
        self.set8(
            regs::FWHW_TXQ_CTRL.offset + 2,
            (BIT_EN_WR_FREE_TAIL >> 16) as u8,
        );
        r.write(regs::BCNQ_BDNY_V1, b);
        r.write16(regs::FIFOPAGE_CTRL_2.offset + 2, b);
        r.write(regs::BCNQ1_BDNY_V1, b);
        r.write(regs::RXFF_BNDY, rxff - C2H_PKT_BUF - 1);
        self.set8(regs::AUTO_LLT_V1.offset, BIT_AUTO_INIT_LLT_V1);
        self.hw_ready(
            Wait::Llt,
            regs::AUTO_LLT_V1.offset,
            u32::from(BIT_AUTO_INIT_LLT_V1),
            0,
        )
        .await?;
        r.write8(regs::CR.offset + 3, 0);
        Ok(())
    }

    /// `init_h2c()` (3081 parts): the H2C queue's bounds in the TX FIFO,
    /// and the check that it starts empty.
    pub(crate) fn init_h2c(&self, l: &FifoLayout) -> Result<(), Error> {
        let r = self.regs;
        let (addr, size) = l.h2cq();
        let head = (r.read(regs::H2C_HEAD) & 0xfffc_0000) | addr;
        r.write(regs::H2C_HEAD, head);
        let rd = (r.read(regs::H2C_READ_ADDR) & 0xfffc_0000) | addr;
        r.write(regs::H2C_READ_ADDR, rd);
        let tail = (r.read(regs::H2C_TAIL) & 0xfffc_0000) | (addr + size);
        r.write(regs::H2C_TAIL, tail);
        let v = (r.read(regs::H2C_INFO) & 0xfc) | 0x01;
        r.write(regs::H2C_INFO, v);
        let v = (r.read(regs::H2C_INFO) & 0xfb) | 0x04;
        r.write(regs::H2C_INFO, v);
        let at = regs::TXDMA_OFFSET_CHK.offset + 1;
        r.write8(at, (r.read8(at) & 0x7f) | 0x80);
        let wp = r.read(regs::H2C_PKT_WRITEADDR);
        let rp = r.read(regs::H2C_PKT_READADDR);
        if wp == u32::MAX || rp == u32::MAX {
            return Err(Error::Gone);
        }
        let free = fifo::h2cq_free(size, wp & 0x3ffff, rp & 0x3ffff);
        if free != size {
            log!(self.hal, Error, "H2C queue mismatch");
            return Err(Fault::H2cQueue { free, size }.into());
        }
        Ok(())
    }

    /// `rtw_drv_info_cfg()` and `rtw_pci_interface_cfg()`.
    pub(crate) fn drv_info_cfg(&self) {
        let r = self.regs;
        r.write(regs::RX_DRVINFO_SZ, crate::wire::rxdesc::PHY_STATUS_SIZE);
        if self.chip.is_3081() {
            let at = regs::TRXFF_BNDY.offset + 1;
            // For rxdesc len = 0 issue
            r.write8(at, (r.read8(at) & 0xf0) | 0x0f);
        }
        self.set32(regs::RCR.offset, BIT_APP_PHYSTS);
        self.clr32(regs::WMAC_OPTION_FUNCTION.offset + 4, (1 << 8) | (1 << 9));
        if let Some(cut) = self.chip.pcie_aux_fast_clk_from_cut
            && self.cut >= cut
        {
            self.mask32(
                regs::HCI_MIX_CFG.offset,
                BIT_PCIE_EMAC_PDN_AUX_TO_FAST_CLK,
                1,
            );
        }
    }

    /// `rtw_dump_physical_efuse_map()`: grant (8051, RTL8814A), bank 0,
    /// 2.5 V LDO off, then one `EF_FLAG` handshake per byte.
    pub(crate) async fn dump_efuse(&self, map: &mut [u8]) -> Result<(), Error> {
        let r = self.regs;
        if self.chip.efuse_grant {
            r.write(regs::EFUSE_ACCESS, EFUSE_ACCESS_ON);
            self.set16(regs::SYS_FUNC_EN.offset, BIT_FEN_ELDR);
            self.set16(regs::SYS_CLKR.offset, BIT_LOADER_CLK_EN | BIT_ANA8M);
        }
        self.mask32(regs::LDO_EFUSE_CTRL.offset, BIT_MASK_EFUSE_BANK_SEL, 0);
        if let Some(l) = self.chip.ldo25 {
            self.clr8(usize::from(l.reg), l.bit);
        }
        let mut ctl = r.read(regs::EFUSE_CTRL);
        for (addr, byte) in map.iter_mut().enumerate() {
            ctl &= !(BIT_MASK_EF_DATA | (BIT_MASK_EF_ADDR << BIT_SHIFT_EF_ADDR));
            ctl |= (addr as u32 & BIT_MASK_EF_ADDR) << BIT_SHIFT_EF_ADDR;
            r.write(regs::EFUSE_CTRL, ctl & !BIT_EF_FLAG);
            ctl = wait::field(
                self.hal,
                Wait::Efuse,
                r,
                regs::EFUSE_CTRL,
                Field::new(31, 1),
                1,
                self.t.efuse,
            )
            .await?;
            *byte = (ctl & BIT_MASK_EF_DATA) as u8;
        }
        if self.chip.efuse_grant {
            r.write(regs::EFUSE_ACCESS, EFUSE_ACCESS_OFF);
        }
        Ok(())
    }

    /// `__rtw_mac_flush_prio_queue()`: until the queue's reserved and
    /// available page counts agree.
    pub(crate) async fn flush_prio_queue(&self, q: u8) -> Result<(), Error> {
        let Some(a) = self.chip.prioq.prio.get(usize::from(q)) else {
            return Ok(());
        };
        let r = self.regs;
        let wsize = self.chip.prioq.wsize;
        let read = |at: u16| {
            if wsize {
                u32::from(r.read16(usize::from(at)))
            } else {
                u32::from(r.read8(usize::from(at)))
            }
        };
        let gone = if wsize { 0xffff } else { 0xff };
        wait::until(self.hal, Wait::PrioFlush(q), self.t.prio_flush, || {
            let (rsvd, avail) = (read(a.rsvd), read(a.avail));
            if rsvd == gone && avail == gone {
                return Some(Err(Error::Gone));
            }
            (rsvd == avail).then_some(Ok(()))
        })
        .await?
    }
}
