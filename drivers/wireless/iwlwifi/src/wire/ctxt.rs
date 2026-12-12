//! The structures the ROM reads to self-load the firmware
//! (`fw/api/ctxt-info.h`, `fw/api/ctxt-info-v2.h`; filled by
//! `iwl_pcie_ctxt_info_init()` and `iwl_pcie_ctxt_info_v2_alloc()`).
//!
//! * 22000: one `struct iwl_context_info` (1792 bytes): the RX rings, the
//!   command queue and a DRAM map of the image's sections.
//! * AX210 and later: `struct iwl_context_info_v2` (104 bytes) pointing at
//!   a `struct iwl_prph_scratch` (control flags, the free RX ring, the
//!   DRAM map) and a `struct iwl_prph_info` page; the image loader goes
//!   in `CSR_IML_DATA_ADDR`.
//!
//! The fixed heads are encoded here as byte arrays; the DRAM maps are
//! 64-entry `__le64` arrays whose slots [`dram_slot`] locates, written one
//! by one as the sections are copied.

use crate::wire::rx::RbSize;
use crate::wire::tfd::{rx_queue_cb_size, tfd_queue_cb_size};
use crate::wire::tlv::Part;

/// `IWL_MAX_DRAM_ENTRY`: sections per part of a DRAM map.
pub const IWL_MAX_DRAM_ENTRY: usize = 64;
/// `sizeof(struct iwl_context_info)`.
pub const CTXT_INFO_SIZE: usize = 1792;
/// Offset of `dram` in `struct iwl_context_info`.
pub const CTXT_INFO_DRAM: usize = 192;
/// `sizeof(struct iwl_context_info_v2)`.
pub const CTXT_INFO_V2_SIZE: usize = 104;
/// `sizeof(struct iwl_prph_scratch)`.
pub const PRPH_SCRATCH_SIZE: usize = 1724;
/// Offset of `dram` in `struct iwl_prph_scratch`.
pub const PRPH_SCRATCH_DRAM: usize = 124;
/// `offsetofend(struct iwl_prph_scratch, dram.common)`: the size the ROM is
/// told without `IWL_PRPH_SCRATCH_EXT_EXT_FSEQ`.
pub const PRPH_SCRATCH_COMMON_END: usize = PRPH_SCRATCH_DRAM + 3 * IWL_MAX_DRAM_ENTRY * 8;
/// The `struct iwl_prph_info` page; its second half carries the dummy
/// TR/CR tail arrays (`PAGE_SIZE / 2`, `3 * PAGE_SIZE / 4`).
pub const PRPH_INFO_PAGE: usize = 4096;

/// `enum iwl_context_info_flags`.
pub mod flags {
    /// `IWL_CTXT_INFO_TFD_FORMAT_LONG`.
    pub const TFD_FORMAT_LONG: u32 = 0x0100;
    /// `IWL_CTXT_INFO_RB_CB_SIZE` shift.
    pub const RB_CB_SIZE_SHIFT: u32 = 4;
    /// `IWL_CTXT_INFO_RB_SIZE` shift.
    pub const RB_SIZE_SHIFT: u32 = 9;
    /// `IWL_PRPH_SCRATCH_IMR_DEBUG_EN`.
    pub const PRPH_IMR_DEBUG_EN: u32 = 1 << 1;
    /// `IWL_PRPH_SCRATCH_MTR_MODE`.
    pub const PRPH_MTR_MODE: u32 = 1 << 17;
    /// `IWL_PRPH_MTR_FORMAT_256B & IWL_PRPH_SCRATCH_MTR_FORMAT`.
    pub const PRPH_MTR_FORMAT_256B: u32 = 0xC0000;
    /// `IWL_PRPH_SCRATCH_TOP_RESET`.
    pub const PRPH_TOP_RESET: u32 = 1 << 30;
}

/// The byte offset of DRAM-map slot `idx` of `part` in a map starting at
/// `base` (`struct iwl_context_info_dram_nonfseq`: `umac_img`, then
/// `lmac_img`, then `virtual_img`).
#[must_use]
pub const fn dram_slot(base: usize, part: Part, idx: usize) -> usize {
    let arr = match part {
        Part::Umac => 0,
        Part::Lmac => 1,
        Part::Paging => 2,
    };
    base + (arr * IWL_MAX_DRAM_ENTRY + idx) * 8
}

/// What `iwl_pcie_ctxt_info_init()` puts in the head of
/// `struct iwl_context_info` (22000).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContextInfo {
    /// `version.mac_id`: the low 16 bits of `CSR_HW_REV`.
    pub mac_id: u16,
    /// The RB size.
    pub rb_size: RbSize,
    /// RX queue entries (a power of two; `RX_QUEUE_CB_SIZE` is capped at 12).
    pub rx_queue_size: u32,
    /// `rbd_cfg.free_rbd_addr`.
    pub free_rbd: u64,
    /// `rbd_cfg.used_rbd_addr`.
    pub used_rbd: u64,
    /// `rbd_cfg.status_wr_ptr`.
    pub status: u64,
    /// `hcmd_cfg.cmd_queue_addr`.
    pub cmd_queue: u64,
    /// The command queue's entries (`hcmd_cfg.cmd_queue_size` is its
    /// `TFD_QUEUE_CB_SIZE`; Linux passes `IWL_CMD_QUEUE_SIZE`).
    pub cmd_queue_size: u32,
}

impl ContextInfo {
    /// `control_flags`: `TFD_FORMAT_LONG`, the RB circular-buffer size
    /// code (at most 12) and the RB size code.
    #[must_use]
    pub const fn control_flags(&self) -> u32 {
        let mut cb = rx_queue_cb_size(self.rx_queue_size);
        if cb > 12 {
            cb = 12;
        }
        flags::TFD_FORMAT_LONG
            | (cb << flags::RB_CB_SIZE_SHIFT)
            | (self.rb_size.ctxt_info_code() << flags::RB_SIZE_SHIFT)
    }

    /// The first [`CTXT_INFO_DRAM`] bytes (version, control, RX and command
    /// queue configuration; the debug and PNVM members zero).
    #[must_use]
    pub const fn encode_head(&self) -> [u8; CTXT_INFO_DRAM] {
        let mut b = [0u8; CTXT_INFO_DRAM];
        put16(&mut b, 0, self.mac_id);
        put16(&mut b, 2, 0);
        put16(&mut b, 4, (CTXT_INFO_SIZE / 4) as u16);
        put32(&mut b, 8, self.control_flags());
        put64(&mut b, 24, self.free_rbd);
        put64(&mut b, 32, self.used_rbd);
        put64(&mut b, 40, self.status);
        put64(&mut b, 48, self.cmd_queue);
        b[56] = tfd_queue_cb_size(self.cmd_queue_size) as u8;
        b
    }
}

/// What `iwl_pcie_ctxt_info_v2_alloc()` puts in `struct
/// iwl_prph_scratch`'s control part (AX210 and later).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrphScratch {
    /// `version.mac_id`: the low 16 bits of `CSR_HW_REV`.
    pub mac_id: u16,
    /// The RB size.
    pub rb_size: RbSize,
    /// `IWL_PRPH_SCRATCH_IMR_DEBUG_EN` (`mac_cfg->imr_enabled`).
    pub imr: bool,
    /// `IWL_PRPH_SCRATCH_TOP_RESET` (a requested TOP reset, Sc and later).
    pub top_reset: bool,
    /// `control_flags_ext`.
    pub control_flags_ext: u32,
    /// `rbd_cfg.free_rbd_addr`.
    pub free_rbd: u64,
    /// `step_cfg.mbx_addr_0` / `mbx_addr_1`.
    pub step: (u32, u32),
}

impl PrphScratch {
    /// `control_flags`.
    #[must_use]
    pub const fn control_flags(&self) -> u32 {
        let mut f =
            self.rb_size.prph_scratch_flags() | flags::PRPH_MTR_MODE | flags::PRPH_MTR_FORMAT_256B;
        if self.imr {
            f |= flags::PRPH_IMR_DEBUG_EN;
        }
        if self.top_reset {
            f |= flags::PRPH_TOP_RESET;
        }
        f
    }

    /// The first [`PRPH_SCRATCH_DRAM`] bytes.
    #[must_use]
    pub const fn encode_head(&self) -> [u8; PRPH_SCRATCH_DRAM] {
        let mut b = [0u8; PRPH_SCRATCH_DRAM];
        put16(&mut b, 0, self.mac_id);
        put16(&mut b, 4, (PRPH_SCRATCH_SIZE / 4) as u16);
        put32(&mut b, 8, self.control_flags());
        put32(&mut b, 12, self.control_flags_ext);
        put64(&mut b, 48, self.free_rbd);
        put32(&mut b, 76, self.step.0);
        put32(&mut b, 80, self.step.1);
        b
    }
}

/// `struct iwl_context_info_v2` as `iwl_pcie_ctxt_info_v2_alloc()` fills
/// it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContextInfoV2 {
    /// `prph_info_base_addr` (the tail arrays follow in the same page).
    pub prph_info: u64,
    /// `prph_scratch_base_addr`.
    pub prph_scratch: u64,
    /// `prph_scratch_size`.
    pub prph_scratch_size: u32,
    /// `cr_head_idx_arr_base_addr`: the RX status word.
    pub rx_status: u64,
    /// `mtr_base_addr`: the command queue's TFDs.
    pub cmd_queue: u64,
    /// `mcr_base_addr`: the RX used ring.
    pub used_rbd: u64,
    /// The command queue's entries.
    pub cmd_queue_size: u32,
    /// RX queue entries.
    pub rx_queue_size: u32,
}

impl ContextInfoV2 {
    /// The 104 bytes.
    #[must_use]
    pub const fn encode(&self) -> [u8; CTXT_INFO_V2_SIZE] {
        let mut b = [0u8; CTXT_INFO_V2_SIZE];
        put64(&mut b, 8, self.prph_info);
        put64(&mut b, 16, self.rx_status);
        put64(
            &mut b,
            24,
            self.prph_info.wrapping_add((PRPH_INFO_PAGE / 2) as u64),
        );
        put64(
            &mut b,
            32,
            self.prph_info.wrapping_add((3 * PRPH_INFO_PAGE / 4) as u64),
        );
        put64(&mut b, 52, self.cmd_queue);
        put64(&mut b, 60, self.used_rbd);
        put16(&mut b, 68, tfd_queue_cb_size(self.cmd_queue_size) as u16);
        put16(&mut b, 70, rx_queue_cb_size(self.rx_queue_size) as u16);
        put64(&mut b, 88, self.prph_scratch);
        put32(&mut b, 96, self.prph_scratch_size);
        b
    }

    /// Decode (for models): the inverse of [`encode`](Self::encode) for
    /// the members it sets; queue sizes come back as powers of two.
    #[must_use]
    pub fn decode(b: &[u8]) -> Self {
        let g64 = |o: usize| u64::from_le_bytes(b[o..o + 8].try_into().unwrap_or([0; 8]));
        let g16 = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
        Self {
            prph_info: g64(8),
            rx_status: g64(16),
            cmd_queue: g64(52),
            used_rbd: g64(60),
            cmd_queue_size: 1u32 << ((u32::from(g16(68)) + 3) & 31),
            rx_queue_size: 1u32 << (u32::from(g16(70)) & 31),
            prph_scratch: g64(88),
            prph_scratch_size: u32::from_le_bytes([b[96], b[97], b[98], b[99]]),
        }
    }
}

const fn put16(b: &mut [u8], o: usize, v: u16) {
    let x = v.to_le_bytes();
    b[o] = x[0];
    b[o + 1] = x[1];
}

const fn put32(buf: &mut [u8], at: usize, v: u32) {
    let bytes = v.to_le_bytes();
    let mut i = 0;
    while i < 4 {
        buf[at + i] = bytes[i];
        i += 1;
    }
}

const fn put64(buf: &mut [u8], at: usize, v: u64) {
    let bytes = v.to_le_bytes();
    let mut i = 0;
    while i < 8 {
        buf[at + i] = bytes[i];
        i += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_constants() {
        // version 8 + control 8 + reserved0 8 + rbd 24 + hcmd 16 +
        // reserved1 16 + dump 16 + edbg 16 + pnvm 16 + reserved2 64.
        assert_eq!(CTXT_INFO_DRAM, 8 + 8 + 8 + 24 + 16 + 16 + 16 + 16 + 16 + 64);
        assert_eq!(CTXT_INFO_SIZE, CTXT_INFO_DRAM + 3 * 64 * 8 + 64);
        // ctrl_cfg 84 + fseq_override 4 + step_analog 4 + reserved 32.
        assert_eq!(PRPH_SCRATCH_DRAM, 84 + 4 + 4 + 32);
        assert_eq!(PRPH_SCRATCH_SIZE, PRPH_SCRATCH_COMMON_END + 8 * 8);
        assert_eq!(dram_slot(CTXT_INFO_DRAM, Part::Lmac, 1), 192 + 512 + 8);
        assert_eq!(dram_slot(0, Part::Paging, 63), (128 + 63) * 8);
    }

    #[test]
    fn context_info_head() {
        let c = ContextInfo {
            mac_id: 0x0354,
            rb_size: RbSize::K4,
            rx_queue_size: 512,
            free_rbd: 0x1000,
            used_rbd: 0x2000,
            status: 0x3000,
            cmd_queue: 0x4000,
            cmd_queue_size: 32,
        };
        // TFD_FORMAT_LONG | cb 9 << 4 | 4K (4) << 9
        assert_eq!(c.control_flags(), 0x100 | (9 << 4) | (4 << 9));
        let h = c.encode_head();
        assert_eq!(&h[..6], &[0x54, 0x03, 0, 0, 0xC0, 0x01]);
        assert_eq!(h[56], 2);
        let big = ContextInfo {
            rx_queue_size: 8192,
            ..c
        };
        assert_eq!((big.control_flags() >> 4) & 0xf, 12);
    }

    proptest! {
        #[test]
        fn v2_round_trips(a in any::<u64>(), s in any::<u64>(), q in any::<u64>(), u in any::<u64>(), r in any::<u64>(),
                          cq in 3u32..17, rq in 1u32..14, sz in any::<u32>()) {
            let v = ContextInfoV2 {
                prph_info: a & !0xFFF, prph_scratch: s, prph_scratch_size: sz, rx_status: r,
                cmd_queue: q, used_rbd: u, cmd_queue_size: 1 << cq, rx_queue_size: 1 << rq,
            };
            prop_assert_eq!(ContextInfoV2::decode(&v.encode()), v);
        }
    }
}
