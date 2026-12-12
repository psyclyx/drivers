//! The LAN Host Memory Cache: the device keeps its queue contexts in host
//! memory the driver lends it, described by segment descriptors (Linux
//! `i40e_hmc.c`, `i40e_hmc.h`, `i40e_lan_hmc.c`: `i40e_init_lan_hmc()`,
//! `i40e_configure_lan_hmc(hw, I40E_HMC_MODEL_DIRECT_ONLY)`,
//! `i40e_create_lan_hmc_object()`, `i40e_add_sd_table_entry()`,
//! `I40E_SET_PF_SD_ENTRY`, `I40E_CLEAR_PF_SD_ENTRY`,
//! `i40e_hmc_get_object_va()`, `i40e_set_lan_tx_queue_context()`,
//! `i40e_set_lan_rx_queue_context()`, `i40e_shutdown_lan_hmc()`).
//!
//! The function's private memory (FPM) holds, from offset 0, the Tx queue
//! contexts, then (512-byte aligned) the Rx queue contexts, then the
//! FCoE objects (none here). Linux's probe uses the direct model: one
//! segment descriptor per 2 MiB of FPM, each pointing at a backing page
//! in host memory. Here the backing pages are one caller buffer of
//! [`HmcLayout::fpm_size`] bytes (page aligned), segment `j` at byte
//! `j * 2 MiB`.
//!
//! The device reads a context when its queue is enabled, so the context
//! write is DMA memory published by the later `QTX_ENA`/`QRX_ENA` store:
//! [`LanHmc::set_tx_context`] syncs it for the device and the caller
//! fences before that store.

use hw::{Barrier, DmaBuffer, Fence, Mmio};

use crate::error::{Error, Invalid, Result};
use crate::regs::{
    GLHMC_FCOEDDPBASE, GLHMC_FCOEDDPCNT, GLHMC_FCOEDDPOBJSZ, GLHMC_FCOEFBASE, GLHMC_FCOEFCNT,
    GLHMC_FCOEFMAX, GLHMC_FCOEFOBJSZ, GLHMC_FCOEMAX, GLHMC_LANQMAX, GLHMC_LANRXBASE,
    GLHMC_LANRXCNT, GLHMC_LANRXOBJSZ, GLHMC_LANTXBASE, GLHMC_LANTXCNT, GLHMC_LANTXOBJSZ,
    PFHMC_SDCMD, PFHMC_SDDATAHIGH, PFHMC_SDDATALOW, SdCmd, SdDataLow, glhmc,
};
use crate::wire::hmc::{RXQ_CTX_LEN, RxqContext, TXQ_CTX_LEN, TxqContext};

/// `I40E_HMC_DIRECT_BP_SIZE`: FPM bytes per segment descriptor.
pub const DIRECT_BP_SIZE: u64 = 0x20_0000;
/// `I40E_HMC_PD_BP_BUF_ALIGNMENT`.
pub const BP_ALIGN: u64 = 4096;
/// `I40E_HMC_L2OBJ_BASE_ALIGNMENT`.
pub const L2OBJ_BASE_ALIGNMENT: u64 = 512;
/// `I40E_HMC_MAX_BP_COUNT`: what `PMSDBPCOUNT` is set to.
pub const MAX_BP_COUNT: u32 = 512;
/// `I40E_HMC_OBJ_SIZE_TXQ` (what `i40e_calculate_l2fpm_size()` uses).
pub const OBJ_SIZE_TXQ: u64 = 128;
/// `I40E_HMC_OBJ_SIZE_RXQ`.
pub const OBJ_SIZE_RXQ: u64 = 32;
/// `I40E_HMC_OBJ_SIZE_FCOE_CNTX`.
pub const OBJ_SIZE_FCOE_CNTX: u64 = 64;
/// `I40E_HMC_OBJ_SIZE_FCOE_FILT`.
pub const OBJ_SIZE_FCOE_FILT: u64 = 64;
/// `I40E_GLHMC_LANTXBASE_FPMLANTXBASE_MASK` (and the Rx/FCoE twins).
pub const FPM_BASE_MASK: u64 = 0xFF_FFFF;

/// `i40e_align_l2obj_base()`: up to the next 512 bytes.
#[inline]
#[must_use]
pub const fn align_l2obj_base(offset: u64) -> u64 {
    let r = offset % L2OBJ_BASE_ALIGNMENT;
    if r > 0 {
        offset + (L2OBJ_BASE_ALIGNMENT - r)
    } else {
        offset
    }
}

/// `i40e_calculate_l2fpm_size()`.
#[inline]
#[must_use]
pub const fn l2fpm_size(txq: u32, rxq: u32, fcoe_cntx: u32, fcoe_filt: u32) -> u64 {
    let mut s = align_l2obj_base(txq as u64 * OBJ_SIZE_TXQ);
    s = align_l2obj_base(s + rxq as u64 * OBJ_SIZE_RXQ);
    s = align_l2obj_base(s + fcoe_cntx as u64 * OBJ_SIZE_FCOE_CNTX);
    align_l2obj_base(s + fcoe_filt as u64 * OBJ_SIZE_FCOE_FILT)
}

/// Segment descriptors for `fpm_size` bytes (`sd_table.sd_cnt`).
#[inline]
#[must_use]
pub const fn sd_count(fpm_size: u64) -> u32 {
    fpm_size.div_ceil(DIRECT_BP_SIZE) as u32
}

/// `I40E_SET_PF_SD_ENTRY`'s `SDDATALOW` for a direct backing page at `pa`.
#[inline]
#[must_use]
pub const fn sd_data_low(pa: u64) -> SdDataLow {
    SdDataLow(
        (pa as u32 & 0xFFFF_F000)
            | (MAX_BP_COUNT << 2) // PMSDBPCOUNT
            | (1 << 1) // PMSDTYPE: direct
            | 1, // PMSDVALID
    )
}

/// `I40E_CLEAR_PF_SD_ENTRY`'s `SDDATALOW` (direct, not valid).
#[inline]
#[must_use]
pub const fn sd_data_low_clear() -> SdDataLow {
    SdDataLow((MAX_BP_COUNT << 2) | (1 << 1))
}

/// `SDCMD` writing entry `idx`.
#[inline]
#[must_use]
pub const fn sd_cmd(idx: u32) -> SdCmd {
    SdCmd((idx & 0xFFF) | (1 << 31))
}

/// The HMC object sizes and maxima the device reports
/// (`GLHMC_*OBJSZ` are powers of two, `GLHMC_*MAX` counts).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HmcSizes {
    /// `GLHMC_LANQMAX`.
    pub lan_qmax: u32,
    /// `GLHMC_LANTXOBJSZ`.
    pub tx_obj_exp: u32,
    /// `GLHMC_LANRXOBJSZ`.
    pub rx_obj_exp: u32,
    /// `GLHMC_FCOEMAX`.
    pub fcoe_max: u32,
    /// `GLHMC_FCOEDDPOBJSZ`.
    pub fcoe_ddp_obj_exp: u32,
    /// `GLHMC_FCOEFMAX`.
    pub fcoe_fmax: u32,
    /// `GLHMC_FCOEFOBJSZ`.
    pub fcoe_f_obj_exp: u32,
}

impl HmcSizes {
    /// Read them (`i40e_init_lan_hmc()`'s `rd32`s). All ones anywhere is
    /// a departed device.
    pub fn read<M: Mmio>(regs: &M) -> Result<Self> {
        let s = Self {
            lan_qmax: regs.read(GLHMC_LANQMAX),
            tx_obj_exp: regs.read(GLHMC_LANTXOBJSZ),
            rx_obj_exp: regs.read(GLHMC_LANRXOBJSZ),
            fcoe_max: regs.read(GLHMC_FCOEMAX),
            fcoe_ddp_obj_exp: regs.read(GLHMC_FCOEDDPOBJSZ),
            fcoe_fmax: regs.read(GLHMC_FCOEFMAX),
            fcoe_f_obj_exp: regs.read(GLHMC_FCOEFOBJSZ),
        };
        let all = [
            s.lan_qmax,
            s.tx_obj_exp,
            s.rx_obj_exp,
            s.fcoe_max,
            s.fcoe_ddp_obj_exp,
            s.fcoe_fmax,
            s.fcoe_f_obj_exp,
        ];
        if all.contains(&u32::MAX) {
            return Err(Error::Gone);
        }
        Ok(s)
    }
}

/// One object kind's place in the FPM (`struct i40e_hmc_obj_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ObjInfo {
    /// `base`: FPM byte offset.
    pub base: u64,
    /// `max_cnt`.
    pub max_cnt: u32,
    /// `cnt`: objects the driver wants.
    pub cnt: u32,
    /// `size`: bytes per object.
    pub size: u64,
}

impl ObjInfo {
    /// FPM offset of object `idx`.
    #[inline]
    #[must_use]
    pub const fn offset(&self, idx: u32) -> u64 {
        self.base + self.size * idx as u64
    }
}

/// The LAN FPM layout (`hw->hmc.hmc_obj[]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HmcLayout {
    /// `I40E_HMC_LAN_TX`.
    pub tx: ObjInfo,
    /// `I40E_HMC_LAN_RX`.
    pub rx: ObjInfo,
    /// `I40E_HMC_FCOE_CTX`.
    pub fcoe_ctx: ObjInfo,
    /// `I40E_HMC_FCOE_FILT`.
    pub fcoe_filt: ObjInfo,
    /// `I40E_HMC_LAN_FULL.size`: `i40e_calculate_l2fpm_size()`.
    pub fpm_size: u64,
}

/// An exponent the size registers may hold (a context is at most 4 KiB).
const fn obj_size(exp: u32) -> Option<u64> {
    if exp > 12 { None } else { Some(1u64 << exp) }
}

/// `i40e_init_lan_hmc(hw, txq, rxq, 0, 0)`: the layout for `txq` Tx and
/// `rxq` Rx contexts, or `Invalid::HmcObjects` if either exceeds
/// `GLHMC_LANQMAX`.
pub fn layout(s: &HmcSizes, txq: u32, rxq: u32) -> Result<HmcLayout, Invalid> {
    let bad = Invalid::HmcObjects {
        requested: txq.max(rxq),
        max: s.lan_qmax,
    };
    let tx_size = obj_size(s.tx_obj_exp).ok_or(bad)?;
    let rx_size = obj_size(s.rx_obj_exp).ok_or(bad)?;
    if txq > s.lan_qmax || rxq > s.lan_qmax {
        return Err(bad);
    }
    let tx = ObjInfo {
        base: 0,
        max_cnt: s.lan_qmax,
        cnt: txq,
        size: tx_size,
    };
    let rx = ObjInfo {
        base: align_l2obj_base(tx.base + u64::from(tx.cnt) * tx.size),
        max_cnt: s.lan_qmax,
        cnt: rxq,
        size: rx_size,
    };
    let fcoe_ctx = ObjInfo {
        base: align_l2obj_base(rx.base + u64::from(rx.cnt) * rx.size),
        max_cnt: s.fcoe_max,
        cnt: 0,
        size: obj_size(s.fcoe_ddp_obj_exp).unwrap_or(0),
    };
    let fcoe_filt = ObjInfo {
        base: align_l2obj_base(fcoe_ctx.base),
        max_cnt: s.fcoe_fmax,
        cnt: 0,
        size: obj_size(s.fcoe_f_obj_exp).unwrap_or(0),
    };
    Ok(HmcLayout {
        tx,
        rx,
        fcoe_ctx,
        fcoe_filt,
        fpm_size: l2fpm_size(txq, rxq, 0, 0),
    })
}

/// The LAN HMC over its backing pages.
pub struct LanHmc<D> {
    backing: D,
    layout: HmcLayout,
    hmc_fn: u8,
    programmed: bool,
}

impl<D: DmaBuffer> LanHmc<D> {
    /// HMC state for function `hmc_fn` (the PF number) over `backing`,
    /// which must hold `layout.fpm_size` bytes, page aligned. Touches
    /// nothing.
    pub fn new(backing: D, layout: HmcLayout, hmc_fn: u8) -> Result<Self> {
        let need = layout.fpm_size as usize;
        if backing.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: backing.len(),
            }
            .into());
        }
        if !backing.bus_addr().is_aligned(BP_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: BP_ALIGN }.into());
        }
        Ok(Self {
            backing,
            layout,
            hmc_fn,
            programmed: false,
        })
    }

    /// The layout.
    #[inline]
    #[must_use]
    pub const fn layout(&self) -> &HmcLayout {
        &self.layout
    }

    /// Have the segment descriptors been written?
    #[inline]
    #[must_use]
    pub const fn is_programmed(&self) -> bool {
        self.programmed
    }

    /// `i40e_configure_lan_hmc(hw, I40E_HMC_MODEL_DIRECT_ONLY)`: zero the
    /// backing pages (Linux's `dma_alloc_coherent()` does), write one
    /// direct segment descriptor per 2 MiB, then the FPM bases (in
    /// 512-byte units) and counts.
    pub fn program<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, regs: &M) {
        let len = self.layout.fpm_size as usize;
        self.backing.zero(0, len);
        self.backing.sync_for_device(0, len);
        b.fence(Fence::DmaWrite);
        for j in 0..sd_count(self.layout.fpm_size) {
            let pa = self
                .backing
                .bus_addr_at((u64::from(j) * DIRECT_BP_SIZE) as usize)
                .0;
            regs.write(PFHMC_SDDATAHIGH, (pa >> 32) as u32);
            regs.write(PFHMC_SDDATALOW, sd_data_low(pa));
            regs.write(PFHMC_SDCMD, sd_cmd(j));
        }
        let f = usize::from(self.hmc_fn);
        let l = &self.layout;
        for (base, cnt, o) in [
            (GLHMC_LANTXBASE, GLHMC_LANTXCNT, l.tx),
            (GLHMC_LANRXBASE, GLHMC_LANRXCNT, l.rx),
            (GLHMC_FCOEDDPBASE, GLHMC_FCOEDDPCNT, l.fcoe_ctx),
            (GLHMC_FCOEFBASE, GLHMC_FCOEFCNT, l.fcoe_filt),
        ] {
            regs.write(glhmc(base, f), ((o.base & FPM_BASE_MASK) / 512) as u32);
            regs.write(glhmc(cnt, f), o.cnt);
        }
        self.programmed = true;
    }

    /// `i40e_shutdown_lan_hmc()`: invalidate every segment descriptor
    /// (`I40E_CLEAR_PF_SD_ENTRY`); the backing pages are the caller's
    /// again once the queues are off.
    pub fn shutdown<M: Mmio>(&mut self, regs: &M) {
        for j in 0..sd_count(self.layout.fpm_size) {
            regs.write(PFHMC_SDDATAHIGH, 0);
            regs.write(PFHMC_SDDATALOW, sd_data_low_clear());
            regs.write(PFHMC_SDCMD, sd_cmd(j));
        }
        self.programmed = false;
    }

    fn object(&self, o: ObjInfo, idx: u16, len: usize) -> Result<usize> {
        if u32::from(idx) >= o.cnt {
            return Err(Invalid::QueueIndex(idx).into());
        }
        let off = o.offset(u32::from(idx)) as usize;
        if off + len > self.layout.fpm_size as usize || (o.size as usize) < len {
            return Err(Invalid::QueueIndex(idx).into());
        }
        Ok(off)
    }

    /// `i40e_clear_lan_tx_queue_context()` + `i40e_set_lan_tx_queue_context()`
    /// for PF queue `q`: the object cleared, the context written and
    /// synced for the device. The device reads it at the queue enable,
    /// which the caller orders after a `Fence::DmaWrite`.
    pub fn set_tx_context(&mut self, q: u16, ctx: &TxqContext) -> Result<()> {
        let size = self.layout.tx.size as usize;
        let off = self.object(self.layout.tx, q, TXQ_CTX_LEN.min(size))?;
        self.backing.zero(off, size);
        let bytes = ctx.encode();
        self.backing
            .write_bytes(off, &bytes[..TXQ_CTX_LEN.min(size)]);
        self.backing.sync_for_device(off, size);
        Ok(())
    }

    /// The Rx twin of [`set_tx_context`](Self::set_tx_context).
    pub fn set_rx_context(&mut self, q: u16, ctx: &RxqContext) -> Result<()> {
        let size = self.layout.rx.size as usize;
        let off = self.object(self.layout.rx, q, RXQ_CTX_LEN.min(size))?;
        self.backing.zero(off, size);
        let bytes = ctx.encode();
        self.backing
            .write_bytes(off, &bytes[..RXQ_CTX_LEN.min(size)]);
        self.backing.sync_for_device(off, size);
        Ok(())
    }

    /// Read the Tx context of `q` back (tests).
    pub fn tx_context(&self, q: u16) -> Result<TxqContext> {
        let off = self.object(self.layout.tx, q, TXQ_CTX_LEN)?;
        let mut b = [0u8; TXQ_CTX_LEN];
        self.backing.read_bytes(off, &mut b);
        Ok(TxqContext::decode(&b))
    }

    /// Hand back the backing pages (after [`shutdown`](Self::shutdown)).
    pub fn into_buffer(self) -> D {
        self.backing
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const SIZES: HmcSizes = HmcSizes {
        lan_qmax: 1536,
        tx_obj_exp: 7,
        rx_obj_exp: 5,
        fcoe_max: 0,
        fcoe_ddp_obj_exp: 6,
        fcoe_fmax: 0,
        fcoe_f_obj_exp: 6,
    };

    #[test]
    fn layout_follows_i40e_init_lan_hmc() {
        let l = layout(&SIZES, 64, 64).unwrap();
        assert_eq!((l.tx.base, l.tx.size), (0, 128));
        assert_eq!((l.rx.base, l.rx.size), (8192, 32));
        assert_eq!(l.fpm_size, 8192 + 2048);
        assert_eq!(sd_count(l.fpm_size), 1);
        let l = layout(&SIZES, 3, 3).unwrap();
        assert_eq!(l.rx.base, 512, "Rx contexts start 512-byte aligned");
        assert_eq!(l.fpm_size, 1024);
        assert!(matches!(
            layout(&SIZES, 1537, 1),
            Err(Invalid::HmcObjects {
                requested: 1537,
                max: 1536
            })
        ));
    }

    #[test]
    fn sd_entries_match_the_macros() {
        let lo = sd_data_low(0x1234_5000);
        assert_eq!(lo.get(SdDataLow::PMSDVALID), 1);
        assert_eq!(lo.get(SdDataLow::PMSDTYPE), 1);
        assert_eq!(lo.get(SdDataLow::PMSDBPCOUNT), 512);
        assert_eq!(lo.0 & 0xFFFF_F000, 0x1234_5000);
        assert_eq!(sd_cmd(3).0, 0x8000_0003);
        assert_eq!(sd_data_low_clear().get(SdDataLow::PMSDVALID), 0);
    }

    proptest! {
        #[test]
        fn objects_never_overlap_and_fit(txq in 0u32..=1536, rxq in 0u32..=1536) {
            let l = layout(&SIZES, txq, rxq).unwrap();
            let tx_end = l.tx.base + u64::from(txq) * l.tx.size;
            prop_assert!(l.rx.base >= tx_end);
            prop_assert_eq!(l.rx.base % 512, 0);
            prop_assert!(l.rx.base + u64::from(rxq) * l.rx.size <= l.fpm_size);
            prop_assert!(u64::from(sd_count(l.fpm_size)) * DIRECT_BP_SIZE >= l.fpm_size);
        }
    }
}
