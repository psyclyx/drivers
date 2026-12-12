//! The TX FIFO layout and queue mapping as pure arithmetic (Linux `mac.c`:
//! `rtw_set_trx_fifo_info()`, `priority_queue_cfg()`'s public-queue count,
//! `txdma_queue_mapping()`, `init_h2c()`'s queue bounds and free count).
//!
//! The TX FIFO is `txff_size / page_size` pages. The top of it is reserved:
//! for the driver's reserved pages (beacon, and the firmware download) and,
//! on 3081 parts, for the firmware's H2C extra/static info, the H2C queue,
//! CPU instructions, the firmware TX buffer and the CSI buffer, stacked
//! downwards. What is left is split between the priority queues, the
//! public queue taking the remainder. Everything here is checked
//! arithmetic over `u32`; Kani proves the layout's invariants.

use crate::chip::{ChipInfo, PageTable, Rqpn};
use crate::regs::bits::{
    BIT_SHIFT_TXDMA_BEQ_MAP, BIT_SHIFT_TXDMA_BKQ_MAP, BIT_SHIFT_TXDMA_HIQ_MAP,
    BIT_SHIFT_TXDMA_MGQ_MAP, BIT_SHIFT_TXDMA_VIQ_MAP, BIT_SHIFT_TXDMA_VOQ_MAP,
};

/// `RSVD_PG_H2C_EXTRAINFO_NUM`.
pub const RSVD_PG_H2C_EXTRAINFO_NUM: u16 = 24;
/// `RSVD_PG_H2C_STATICINFO_NUM`.
pub const RSVD_PG_H2C_STATICINFO_NUM: u16 = 8;
/// `RSVD_PG_H2CQ_NUM`.
pub const RSVD_PG_H2CQ_NUM: u16 = 8;
/// `RSVD_PG_CPU_INSTRUCTION_NUM`.
pub const RSVD_PG_CPU_INSTRUCTION_NUM: u16 = 0;
/// `RSVD_PG_FW_TXBUF_NUM`.
pub const RSVD_PG_FW_TXBUF_NUM: u16 = 4;
/// `TX_PAGE_SIZE_SHIFT`.
pub const TX_PAGE_SIZE_SHIFT: u32 = 7;
/// `C2H_PKT_BUF`: the RX FIFO tail kept for C2H packets.
pub const C2H_PKT_BUF: u32 = 256;
/// `REPORT_BUF` (8051 parts).
pub const REPORT_BUF: u32 = 128;

/// `struct rtw_fifo_conf`: the reserved-page layout, in pages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FifoLayout {
    /// `txff_pg_num`.
    pub txff_pg_num: u16,
    /// `rsvd_pg_num`.
    pub rsvd_pg_num: u16,
    /// `acq_pg_num`: pages left for the priority and public queues.
    pub acq_pg_num: u16,
    /// `rsvd_boundary`: the first reserved page.
    pub rsvd_boundary: u16,
    /// `rsvd_drv_pg_num`.
    pub rsvd_drv_pg_num: u16,
    /// `rsvd_drv_addr`.
    pub rsvd_drv_addr: u16,
    /// `rsvd_h2c_info_addr` (3081).
    pub rsvd_h2c_info_addr: u16,
    /// `rsvd_h2c_sta_info_addr` (3081).
    pub rsvd_h2c_sta_info_addr: u16,
    /// `rsvd_h2cq_addr` (3081).
    pub rsvd_h2cq_addr: u16,
    /// `rsvd_cpu_instr_addr` (3081).
    pub rsvd_cpu_instr_addr: u16,
    /// `rsvd_fw_txbuf_addr` (3081).
    pub rsvd_fw_txbuf_addr: u16,
    /// `rsvd_csibuf_addr` (3081).
    pub rsvd_csibuf_addr: u16,
}

/// `rtw_set_trx_fifo_info()`: the layout for a TX FIFO of `txff_size`
/// bytes in `page_size` pages; `None` where Linux fails (`-ENOMEM`: more
/// reserved pages than the FIFO has; `-EINVAL`: the driver's pages do not
/// start at the boundary, which the stacking guarantees, or a zero page size).
#[must_use]
pub fn layout(
    txff_size: u32,
    page_size: u16,
    rsvd_drv_pg_num: u16,
    csi_buf_pg_num: u8,
    is_3081: bool,
) -> Option<FifoLayout> {
    if page_size == 0 {
        return None;
    }
    let txff = txff_size / u32::from(page_size);
    let txff_pg_num = u16::try_from(txff).ok()?;
    let csi = u16::from(csi_buf_pg_num);
    let rsvd = if is_3081 {
        u32::from(rsvd_drv_pg_num)
            + u32::from(RSVD_PG_H2C_EXTRAINFO_NUM)
            + u32::from(RSVD_PG_H2C_STATICINFO_NUM)
            + u32::from(RSVD_PG_H2CQ_NUM)
            + u32::from(RSVD_PG_CPU_INSTRUCTION_NUM)
            + u32::from(RSVD_PG_FW_TXBUF_NUM)
            + u32::from(csi)
    } else {
        u32::from(rsvd_drv_pg_num)
    };
    if rsvd > txff {
        return None;
    }
    let rsvd_pg_num = rsvd as u16;
    let boundary = txff_pg_num - rsvd_pg_num;
    let mut l = FifoLayout {
        txff_pg_num,
        rsvd_pg_num,
        acq_pg_num: boundary,
        rsvd_boundary: boundary,
        rsvd_drv_pg_num,
        rsvd_drv_addr: 0,
        rsvd_h2c_info_addr: 0,
        rsvd_h2c_sta_info_addr: 0,
        rsvd_h2cq_addr: 0,
        rsvd_cpu_instr_addr: 0,
        rsvd_fw_txbuf_addr: 0,
        rsvd_csibuf_addr: 0,
    };
    // Stacked downwards from the top; every subtraction stays above the
    // boundary because the sum of what is subtracted is `rsvd_pg_num`.
    let mut cur = txff_pg_num;
    if is_3081 {
        cur -= csi;
        l.rsvd_csibuf_addr = cur;
        cur -= RSVD_PG_FW_TXBUF_NUM;
        l.rsvd_fw_txbuf_addr = cur;
        cur -= RSVD_PG_CPU_INSTRUCTION_NUM;
        l.rsvd_cpu_instr_addr = cur;
        cur -= RSVD_PG_H2CQ_NUM;
        l.rsvd_h2cq_addr = cur;
        cur -= RSVD_PG_H2C_STATICINFO_NUM;
        l.rsvd_h2c_sta_info_addr = cur;
        cur -= RSVD_PG_H2C_EXTRAINFO_NUM;
        l.rsvd_h2c_info_addr = cur;
    }
    cur -= rsvd_drv_pg_num;
    l.rsvd_drv_addr = cur;
    if l.rsvd_boundary != l.rsvd_drv_addr {
        return None;
    }
    Some(l)
}

/// The layout for a chip row.
#[must_use]
pub fn for_chip(chip: &ChipInfo) -> Option<FifoLayout> {
    layout(
        chip.txff_size,
        chip.page_size,
        chip.rsvd_drv_pg_num,
        chip.csi_buf_pg_num,
        chip.is_3081(),
    )
}

impl FifoLayout {
    /// `priority_queue_cfg()`: the public queue's pages (`acq_pg_num`
    /// less the priority queues and the gap); `None` if they do not fit.
    #[must_use]
    pub fn pubq(&self, pg: &PageTable) -> Option<u16> {
        self.acq_pg_num
            .checked_sub(pg.hq)?
            .checked_sub(pg.lq)?
            .checked_sub(pg.nq)?
            .checked_sub(pg.exq)?
            .checked_sub(pg.gapq)
    }

    /// `init_h2c()`: the H2C queue's start and size in FIFO bytes.
    #[must_use]
    pub const fn h2cq(&self) -> (u32, u32) {
        (
            (self.rsvd_h2cq_addr as u32) << TX_PAGE_SIZE_SHIFT,
            (RSVD_PG_H2CQ_NUM as u32) << TX_PAGE_SIZE_SHIFT,
        )
    }

    /// `rtw_fw_send_general_info()`: the firmware TX buffer's page offset
    /// from the reserved boundary.
    #[must_use]
    pub const fn fw_tx_boundary(&self) -> u8 {
        self.rsvd_fw_txbuf_addr.wrapping_sub(self.rsvd_boundary) as u8
    }
}

/// `txdma_queue_mapping()`'s `REG_TXDMA_PQ_MAP` value.
#[must_use]
pub const fn pq_map(r: &Rqpn) -> u16 {
    ((r.hi as u16 & 3) << BIT_SHIFT_TXDMA_HIQ_MAP)
        | ((r.mg as u16 & 3) << BIT_SHIFT_TXDMA_MGQ_MAP)
        | ((r.bk as u16 & 3) << BIT_SHIFT_TXDMA_BKQ_MAP)
        | ((r.be as u16 & 3) << BIT_SHIFT_TXDMA_BEQ_MAP)
        | ((r.vi as u16 & 3) << BIT_SHIFT_TXDMA_VIQ_MAP)
        | ((r.vo as u16 & 3) << BIT_SHIFT_TXDMA_VOQ_MAP)
}

/// `init_h2c()`: the queue's free bytes from its write and read pointers
/// (`wp >= rp ? size - (wp - rp) : rp - wp`).
#[inline]
#[must_use]
pub const fn h2cq_free(size: u32, wp: u32, rp: u32) -> u32 {
    if wp >= rp {
        size.wrapping_sub(wp - rp)
    } else {
        rp - wp
    }
}

/// `BIT_RQPN_NE(n, e)` (8051 parts).
#[inline]
#[must_use]
pub const fn rqpn_ne(n: u16, e: u16) -> u32 {
    (n as u32 & 0xff) | ((e as u32 & 0xff) << 16)
}

/// `BIT_RQPN_HLP(h, l, p)` (8051 parts), `LD_RQPN` included.
#[inline]
#[must_use]
pub const fn rqpn_hlp(h: u16, l: u16, p: u16) -> u32 {
    (1 << 31) | (h as u32 & 0xff) | ((l as u32 & 0xff) << 8) | ((p as u32 & 0xff) << 16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::{CHIPS, RTL8723D, RTL8822B, RTL8822C};

    #[test]
    fn every_chip_has_a_layout() {
        for c in CHIPS {
            let l = for_chip(c).unwrap_or_else(|| panic!("{}", c.name));
            assert!(l.pubq(&c.page_table).is_some(), "{}", c.name);
        }
        let b = for_chip(&RTL8822B).unwrap();
        assert_eq!(
            (b.txff_pg_num, b.rsvd_pg_num, b.rsvd_boundary),
            (2048, 52, 1996)
        );
        assert_eq!((b.rsvd_h2cq_addr, b.rsvd_fw_txbuf_addr), (2044 - 8, 2044));
        assert_eq!(b.fw_tx_boundary(), 48);
        assert_eq!(b.pubq(&RTL8822B.page_table), Some(1996 - 257));
        let c = for_chip(&RTL8822C).unwrap();
        assert_eq!(c.rsvd_csibuf_addr, 1998);
        let d = for_chip(&RTL8723D).unwrap();
        assert_eq!(
            (d.txff_pg_num, d.rsvd_pg_num, d.rsvd_drv_addr),
            (256, 8, 248)
        );
        assert_eq!(pq_map(&RTL8822B.rqpn), 0xc5a0);
    }

    #[test]
    fn refuses_what_linux_refuses() {
        assert!(layout(52 * 128 - 1, 128, 8, 0, true).is_none());
        assert!(layout(4096, 0, 8, 0, true).is_none());
        assert_eq!(h2cq_free(1024, 100, 100), 1024);
        assert_eq!(h2cq_free(1024, 100, 300), 200);
    }
}
