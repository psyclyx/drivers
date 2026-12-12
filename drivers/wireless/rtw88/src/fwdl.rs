//! Firmware download (Linux `mac.c`: `__rtw_download_firmware()`,
//! `download_firmware_reg_backup()`, `download_firmware_reset_platform()`,
//! `start_download_firmware()`, `download_firmware_to_mem()`,
//! `iddma_download_firmware()`, `iddma_enable()`, `check_fw_checksum()`,
//! `download_firmware_end_flow()`, `download_firmware_validate()`, and the
//! 8051 path `__rtw_download_firmware_legacy()`,
//! `en_download_firmware_legacy()`, `rtw_write_firmware_page()`,
//! `download_firmware_validate_legacy()`; `fw.c`
//! `rtw_fw_write_data_rsvd_page()`; `pci.c` `rtw_pci_write_data_rsvd_page()`).
//!
//! A 3081 image goes up memory by memory, 4 KiB at a time: each part is
//! written into the TX FIFO's reserved page through the beacon queue, then
//! the on-chip DDMA engine copies it to its destination accumulating a
//! checksum; after each memory the checksum status decides its `DW_OK` /
//! `CHKSUM_OK` bits. The plan of parts is [`steps`]: a pure iterator
//! Kani checks against the image. An 8051 image is written through the
//! 4 KiB register window at `0x1000`, page by page.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, log, wait};

use crate::error::{Error, Fault, Invalid, Wait};
use crate::power::Env;
use crate::regs::{self, bits::*, ocp};
use crate::rsvd::RsvdPage;
use crate::wire::fw::{FwImage, chunk, legacy_pages};
use crate::wire::txdesc::TxDesc;

/// One step of a 3081 download.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// `DDMACH0_RESET_CHKSUM_STS`: a memory begins.
    Begin,
    /// One part: `len` bytes from file offset `src` to OCP address `dst`;
    /// `first` starts the checksum (no `CHKSUM_CONT`).
    Part {
        /// File offset.
        src: u32,
        /// Destination.
        dst: u32,
        /// Bytes (at most 4 KiB).
        len: u32,
        /// First part of its memory.
        first: bool,
    },
    /// `check_fw_checksum(dst)`: the memory at `dst` is complete.
    Check {
        /// The memory's destination.
        dst: u32,
    },
}

/// The steps of a 3081 download (`start_download_firmware()`'s three
/// `download_firmware_to_mem()` calls), in order.
pub fn steps(img: &FwImage) -> impl Iterator<Item = Step> + '_ {
    img.parts().flat_map(|p| {
        let parts = (0u32..)
            .map_while(move |n| chunk(p.len, n).map(|c| (n, c)))
            .map(move |(n, (at, len))| Step::Part {
                src: p.offset + at,
                dst: p.dst.wrapping_add(at),
                len,
                first: n == 0,
            });
        core::iter::once(Step::Begin)
            .chain(parts)
            .chain(core::iter::once(Step::Check { dst: p.dst }))
    })
}

/// `struct rtw_backup_info`: a register to restore after the download.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Backup {
    len: u8,
    reg: usize,
    val: u32,
}

/// `DLFW_RESTORE_REG_NUM`.
pub(crate) const DLFW_RESTORE_REG_NUM: usize = 6;

/// `FW_START_ADDR_LEGACY`.
pub const FW_START_ADDR_LEGACY: usize = 0x1000;

impl<H: Hal + ?Sized, M: Mmio> Env<'_, H, M> {
    /// `rtw_fw_write_data_rsvd_page()` with `rtw_pci_write_data_rsvd_page()`:
    /// put `payload` in the reserved page at `pg_addr` and wait for it to
    /// land. `boundary` is the reserved-page head restored afterwards
    /// (`fifo.rsvd_boundary`, 0 until the FIFO is configured).
    pub(crate) async fn write_rsvd_page<D: DmaBuffer>(
        &self,
        rsvd: &mut RsvdPage<D>,
        pg_addr: u16,
        payload: &[u8],
        boundary: u16,
        band_2g: bool,
    ) -> Result<(), Error> {
        if payload.is_empty() {
            return Err(Invalid::BufferTooSmall { need: 1, have: 0 }.into());
        }
        let r = self.regs;
        let bcn_ctrl = r.read(regs::BCN_CTRL);
        if self.chip.is_3081() {
            let pg = (pg_addr & BIT_MASK_BCN_HEAD_1_V1) | BIT_BCN_VALID_V1;
            r.write16(regs::FIFOPAGE_CTRL_2.offset, pg);
        } else {
            self.set32(regs::DWBCN0_CTRL.offset, BIT_BCN_VALID);
        }
        let cr1 = r.read8(regs::CR.offset + 1);
        r.write8(regs::CR.offset + 1, cr1 | (BIT_ENSWBCN >> 8) as u8);
        r.write(
            regs::BCN_CTRL,
            (bcn_ctrl & !BIT_EN_BCN_FUNCTION) | BIT_DIS_TSF_UDT,
        );
        let txq2 = regs::FWHW_TXQ_CTRL.offset + 2;
        let txq = r.read8(txq2);
        r.write8(txq2, txq & !((BIT_EN_BCNQ_DL >> 16) as u8));
        // linux: rtw_tx_write_data_rsvd_page_get(); bmc from the payload's "address 1"
        let bmc = payload.get(4).is_some_and(|b| b & 1 != 0);
        let desc = TxDesc::rsvd_page(payload.len() as u16, self.chip.tx_pkt_desc_sz, bmc, band_2g);
        let ret = match rsvd.load(&desc, payload) {
            Ok(()) => {
                // reserved pages go through beacon queue
                self.hal.fence(Fence::DmaWrite);
                let w = r.read(regs::TXBD_BCN_WORK);
                r.write(regs::TXBD_BCN_WORK, w | BIT_PCI_BCNQ_FLAG);
                let (at, mask) = if self.chip.is_3081() {
                    (regs::FIFOPAGE_CTRL_2.offset, u32::from(BIT_BCN_VALID_V1))
                } else {
                    (regs::DWBCN0_CTRL.offset, BIT_BCN_VALID)
                };
                self.hw_ready(Wait::BcnValid, at, mask, mask)
                    .await
                    .map(drop)
            }
            Err(e) => Err(e.into()),
        };
        if let Err(ref e) = ret {
            log!(self.hal, Error, "failed to write data to rsvd page: {e}");
        }
        // linux: restore:
        r.write16(regs::FIFOPAGE_CTRL_2.offset, boundary | BIT_BCN_VALID_V1);
        r.write(regs::BCN_CTRL, bcn_ctrl);
        r.write8(txq2, txq);
        r.write8(regs::CR.offset + 1, cr1);
        ret
    }

    /// `download_firmware_reg_backup()`: back up six registers and set the
    /// download's queue mapping, page numbers and beacon control.
    pub(crate) fn dlfw_backup(&self) -> [Backup; DLFW_RESTORE_REG_NUM] {
        let r = self.regs;
        let pq1 = regs::TXDMA_PQ_MAP.offset + 1;
        let b0 = Backup {
            len: 1,
            reg: pq1,
            val: u32::from(r.read8(pq1)),
        };
        // linux: RTW_DMA_MAPPING_HIGH << 6: DLFW only uses HIQ
        r.write8(pq1, 3 << 6);
        let b1 = Backup {
            len: 1,
            reg: regs::CR.offset,
            val: u32::from(r.read8(regs::CR.offset)),
        };
        let b2 = Backup {
            len: 4,
            reg: regs::H2CQ_CSR.offset,
            val: BIT_H2CQ_FULL,
        };
        r.write8(regs::CR.offset, (BIT_HCI_TXDMA_EN | BIT_TXDMA_EN) as u8);
        r.write(regs::H2CQ_CSR, BIT_H2CQ_FULL);
        let f1 = regs::fifopage_info(1).offset;
        let b3 = Backup {
            len: 2,
            reg: f1,
            val: u32::from(r.read16(f1)),
        };
        let b4 = Backup {
            len: 4,
            reg: regs::RQPN_CTRL_2.offset,
            val: r.read(regs::RQPN_CTRL_2) | BIT_LD_RQPN,
        };
        r.write16(f1, 0x200);
        r.write(regs::RQPN_CTRL_2, b4.val);
        let tmp = r.read(regs::BCN_CTRL);
        let b5 = Backup {
            len: 1,
            reg: regs::BCN_CTRL.offset,
            val: u32::from(tmp),
        };
        r.write(
            regs::BCN_CTRL,
            (tmp & !BIT_EN_BCN_FUNCTION) | BIT_DIS_TSF_UDT,
        );
        [b0, b1, b2, b3, b4, b5]
    }

    /// `rtw_restore_reg()`.
    pub(crate) fn dlfw_restore(&self, b: &[Backup]) {
        for x in b {
            match x.len {
                1 => self.regs.write8(x.reg, x.val as u8),
                2 => self.regs.write16(x.reg, x.val as u16),
                4 => self.regs.write32(x.reg, x.val),
                _ => {}
            }
        }
    }

    /// `download_firmware_reset_platform()`.
    pub(crate) fn dlfw_reset_platform(&self) {
        let dmem = regs::CPU_DMEM_CON.offset + 2;
        let clk = regs::SYS_CLK_CTRL.offset + 1;
        self.clr8(dmem, (BIT_WL_PLATFORM_RST >> 16) as u8);
        self.clr8(clk, (BIT_CPU_CLK_EN >> 8) as u8);
        self.set8(dmem, (BIT_WL_PLATFORM_RST >> 16) as u8);
        self.set8(clk, (BIT_CPU_CLK_EN >> 8) as u8);
    }

    /// `start_download_firmware()`: `MCUFWDL_EN`, then every [`Step`].
    pub(crate) async fn dlfw_start<D: DmaBuffer>(
        &self,
        rsvd: &mut RsvdPage<D>,
        file: &[u8],
        img: &FwImage,
        band_2g: bool,
    ) -> Result<(), Error> {
        let r = self.regs;
        let v = (r.read16(regs::MCUFW_CTRL.offset) & 0x3800) | BIT_MCUFWDL_EN as u16;
        r.write16(regs::MCUFW_CTRL.offset, v);
        let desc_sz = u32::from(self.chip.tx_pkt_desc_sz);
        for s in steps(img) {
            match s {
                Step::Begin => self.set32(regs::DDMA_CH0CTRL.offset, BIT_DDMACH0_RESET_CHKSUM_STS),
                Step::Part {
                    src,
                    dst,
                    len,
                    first,
                } => {
                    let bytes = &file[src as usize..(src + len) as usize];
                    // linux: send_firmware_pkt(rtwdev, (u16)(src >> 7), ..) with src = 0
                    self.write_rsvd_page(rsvd, 0, bytes, 0, band_2g).await?;
                    self.iddma(ocp::TXBUF + desc_sz, dst, len, first).await?;
                }
                Step::Check { dst } => self.check_fw_checksum(dst)?,
            }
        }
        Ok(())
    }

    /// `iddma_download_firmware()` + `iddma_enable()`.
    async fn iddma(&self, src: u32, dst: u32, len: u32, first: bool) -> Result<(), Error> {
        let at = regs::DDMA_CH0CTRL.offset;
        self.hw_ready(Wait::Ddma, at, BIT_DDMACH0_OWN, 0).await?;
        let mut ctrl = BIT_DDMACH0_CHKSUM_EN | BIT_DDMACH0_OWN | (len & BIT_MASK_DDMACH0_DLEN);
        if !first {
            ctrl |= BIT_DDMACH0_CHKSUM_CONT;
        }
        self.regs.write(regs::DDMA_CH0SA, src);
        self.regs.write(regs::DDMA_CH0DA, dst);
        self.regs.write(regs::DDMA_CH0CTRL, ctrl);
        self.hw_ready(Wait::Ddma, at, BIT_DDMACH0_OWN, 0).await?;
        Ok(())
    }

    /// `check_fw_checksum()`.
    fn check_fw_checksum(&self, addr: u32) -> Result<(), Error> {
        let r = self.regs;
        let ctl = r.read8(regs::MCUFW_CTRL.offset);
        let ddma = r.read(regs::DDMA_CH0CTRL);
        if ddma == u32::MAX {
            return Err(Error::Gone);
        }
        let (dw, ok) = if addr < ocp::DMEM {
            (BIT_IMEM_DW_OK as u8, BIT_IMEM_CHKSUM_OK as u8)
        } else {
            (BIT_DMEM_DW_OK as u8, BIT_DMEM_CHKSUM_OK as u8)
        };
        if ddma & BIT_DDMACH0_CHKSUM_STS != 0 {
            r.write8(regs::MCUFW_CTRL.offset, (ctl | dw) & !ok);
            log!(self.hal, Error, "invalid fw checksum");
            return Err(Fault::FwChecksum(addr).into());
        }
        r.write8(regs::MCUFW_CTRL.offset, ctl | dw | ok);
        Ok(())
    }

    /// `download_firmware_end_flow()`.
    pub(crate) fn dlfw_end_flow(&self) {
        let r = self.regs;
        r.write(regs::TXDMA_STATUS, BTI_PAGE_OVF);
        let v = r.read16(regs::MCUFW_CTRL.offset);
        let ok = BIT_CHECK_SUM_OK as u16;
        if v & ok != ok {
            return;
        }
        r.write16(
            regs::MCUFW_CTRL.offset,
            (v | BIT_FW_DW_RDY as u16) & !(BIT_MCUFWDL_EN as u16),
        );
    }

    /// `download_firmware_validate()`: `FW_READY` within the bound; a
    /// timeout with the firmware key at `ILLEGAL_KEY_GROUP` is [`Fault::FwKey`].
    pub(crate) async fn dlfw_validate(&self) -> Result<(), Error> {
        match self
            .hw_ready(
                Wait::FwReady,
                regs::MCUFW_CTRL.offset,
                FW_READY_MASK,
                FW_READY,
            )
            .await
        {
            Ok(_) => Ok(()),
            Err(Error::Timeout {
                waiting_for,
                timeout,
            }) => {
                let key = self.regs.read(regs::FW_DBG7);
                if key == u32::MAX {
                    return Err(Error::Gone);
                }
                if key & FW_KEY_MASK == ILLEGAL_KEY_GROUP {
                    log!(self.hal, Error, "invalid fw key");
                    return Err(Fault::FwKey.into());
                }
                Err(Error::Timeout {
                    waiting_for,
                    timeout,
                })
            }
            Err(e) => Err(e),
        }
    }

    /// `__rtw_download_firmware()`'s failure exit: `MCUFWDL_EN` off, CPU on.
    pub(crate) fn dlfw_fail(&self) {
        self.clr8(regs::MCUFW_CTRL.offset, BIT_MCUFWDL_EN as u8);
        self.set8(regs::SYS_FUNC_EN.offset + 1, BIT_FEN_CPUEN);
    }
}

impl<H: Sleep + Diag + ?Sized, M: Mmio> Env<'_, H, M> {
    /// `en_download_firmware_legacy(true)`: restart the CPU and hold
    /// `MCUFWDL_EN` (re-set until it sticks; Linux carries on if it never does).
    pub(crate) async fn legacy_dl_enable(&self) -> Result<(), Error> {
        self.wlan_cpu_enable(false);
        self.wlan_cpu_enable(true);
        let r = self.regs;
        let at = regs::MCUFW_CTRL.offset;
        self.set8(at, BIT_MCUFWDL_EN as u8);
        let stuck = wait::until(self.hal, Wait::FwdlEnable, self.t.fwdl_enable, || {
            let v = r.read8(at);
            if v & BIT_MCUFWDL_EN as u8 != 0 {
                return Some(());
            }
            r.write8(at, v | BIT_MCUFWDL_EN as u8);
            None
        })
        .await;
        if r.read(regs::SYS_CFG1) == u32::MAX {
            return Err(Error::Gone);
        }
        if stuck.is_err() {
            log!(self.hal, Error, "failed to check fw download ready");
        }
        // linux: en_download_firmware_legacy() carries on either way
        hw::ignore(self.hal, Wait::FwdlEnable, stuck);
        self.clr32(at, BIT_ROM_DLEN);
        Ok(())
    }

    /// `download_firmware_legacy()`: every page through the window, then
    /// `FWDL_CHK_RPT`.
    pub(crate) async fn legacy_download(&self, code: &[u8]) -> Result<(), Error> {
        let at = regs::MCUFW_CTRL.offset;
        self.set8(at, BIT_FWDL_CHK_RPT as u8);
        let (full, last) = legacy_pages(code.len() as u32);
        let page_size = crate::wire::fw::DLFW_PAGE_SIZE_LEGACY as usize;
        for page in 0..full {
            let o = page as usize * page_size;
            self.write_firmware_page(page, &code[o..o + page_size]);
        }
        if last != 0 {
            let o = full as usize * page_size;
            self.write_firmware_page(full, &code[o..]);
        }
        if let Err(e) = self
            .hw_ready(Wait::FwdlReport, at, BIT_FWDL_CHK_RPT, BIT_FWDL_CHK_RPT)
            .await
        {
            log!(self.hal, Error, "failed to check download firmware report");
            return Err(e);
        }
        Ok(())
    }

    /// `rtw_write_firmware_page()`: select the page in `ROM_PGE`, then
    /// write it a dword at a time (a short tail zero-padded).
    fn write_firmware_page(&self, page: u32, data: &[u8]) {
        let r = self.regs;
        let v =
            (r.read(regs::MCUFW_CTRL) & !BIT_ROM_PGE) | ((page << BIT_SHIFT_ROM_PGE) & BIT_ROM_PGE);
        r.write(regs::MCUFW_CTRL, v);
        for (i, w) in data.chunks(4).enumerate() {
            let mut b = [0u8; 4];
            b[..w.len()].copy_from_slice(w);
            r.write32(FW_START_ADDR_LEGACY + 4 * i, u32::from_le_bytes(b));
        }
    }

    /// `download_firmware_validate_legacy()`.
    pub(crate) async fn legacy_validate(&self) -> Result<(), Error> {
        let r = self.regs;
        let v = (r.read(regs::MCUFW_CTRL) | BIT_MCUFWDL_RDY) & !BIT_WINTINI_RDY;
        r.write(regs::MCUFW_CTRL, v);
        self.wlan_cpu_enable(false);
        self.wlan_cpu_enable(true);
        let ready = wait::until(
            self.hal,
            Wait::FwReadyLegacy,
            self.t.fw_ready_legacy,
            || {
                let v = r.read(regs::MCUFW_CTRL);
                if v == u32::MAX {
                    return Some(Err(Error::Gone));
                }
                (v & FW_READY_LEGACY == FW_READY_LEGACY).then_some(Ok(()))
            },
        )
        .await;
        match ready {
            Ok(r) => r,
            Err(e) => {
                log!(self.hal, Error, "failed to validate firmware");
                Err(e.into())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::Wcpu;
    use std::vec::Vec;

    #[test]
    fn steps_cover_every_memory_in_4k_parts() {
        let mut f = std::vec![0u8; 64];
        f[0x24..0x28].copy_from_slice(&(5000u32 - 8).to_le_bytes());
        f[0x30..0x34].copy_from_slice(&(100u32 - 8).to_le_bytes());
        f[0x20..0x24].copy_from_slice(&0x8020_0000u32.to_le_bytes());
        f[0x3c..0x40].copy_from_slice(&0x8003_0000u32.to_le_bytes());
        f.resize(64 + 5100, 0);
        let img = FwImage::parse(&f, Wcpu::W3081).unwrap();
        let s: Vec<_> = steps(&img).collect();
        assert_eq!(
            s,
            [
                Step::Begin,
                Step::Part {
                    src: 64,
                    dst: 0x20_0000,
                    len: 4096,
                    first: true
                },
                Step::Part {
                    src: 64 + 4096,
                    dst: 0x20_1000,
                    len: 904,
                    first: false
                },
                Step::Check { dst: 0x20_0000 },
                Step::Begin,
                Step::Part {
                    src: 5064,
                    dst: 0x3_0000,
                    len: 100,
                    first: true
                },
                Step::Check { dst: 0x3_0000 },
            ]
        );
    }
}
