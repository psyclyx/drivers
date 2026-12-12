//! The backing-store commands: context memory the P5 and later firmware
//! keeps in host memory (`include/linux/bnxt/hsi.h`
//! `hwrm_func_backing_store_qcaps_output`, `_cfg_input`,
//! `_qcaps_v2_input`/`_output`, `_cfg_v2_input`; `bnxt.c`
//! `bnxt_hwrm_func_backing_store_qcaps()`, `_qcaps_v2()`,
//! `bnxt_hwrm_func_backing_store_cfg()`, `_cfg_v2()`,
//! `bnxt_hwrm_set_pg_attr()`).
//!
//! Thor's firmware keeps its QP, SRQ, CQ, VNIC, statistics, TQM ring (and,
//! with RoCE, MR/AV and timer) contexts in pages the host gives it. QCAPS
//! says how big each entry is and how many the function may have; CFG
//! hands over, per context type (per instance for the fast-path TQM
//! rings), the entry count, the page size and the depth of the page table
//! with its address. P7 firmware (`BS_V2_SUPPORTED`) asks per type with
//! QCAPS_V2 and is configured per type and instance with CFG_V2.
//!
//! Pure encode/decode; the sizing and the page tables are
//! [`crate::ctx`]'s.

use hw::ByteSource;

use super::cmd::{Command, Req};
use super::hwrm::req_type;

/// Context types (`FUNC_BACKING_STORE_QCAPS_V2_REQ_TYPE_*`, Linux
/// `BNXT_CTX_*`).
pub mod ctx_type {
    /// `QP`.
    pub const QP: u16 = 0x0;
    /// `SRQ`.
    pub const SRQ: u16 = 0x1;
    /// `CQ`.
    pub const CQ: u16 = 0x2;
    /// `VNIC`.
    pub const VNIC: u16 = 0x3;
    /// `STAT`.
    pub const STAT: u16 = 0x4;
    /// `SP_TQM_RING` (`BNXT_CTX_STQM`).
    pub const STQM: u16 = 0x5;
    /// `FP_TQM_RING` (`BNXT_CTX_FTQM`).
    pub const FTQM: u16 = 0x6;
    /// `MRAV`.
    pub const MRAV: u16 = 0xe;
    /// `TIM`.
    pub const TIM: u16 = 0xf;
    /// `BNXT_CTX_V2_MAX`: one past `ERR_QPC_TRACE`, where Linux's
    /// QCAPS_V2 walk stops.
    pub const V2_MAX: u16 = 0x2c;
    /// `INVALID`.
    pub const INVALID: u16 = 0xffff;
}

/// `FUNC_BACKING_STORE_QCAPS_V2_RESP_FLAGS_*`.
pub mod v2_flags {
    /// `ENABLE_CTX_KIND_INIT`: `ctx_init_value` applies at `ctx_init_offset`.
    pub const ENABLE_CTX_KIND_INIT: u32 = 0x1;
    /// `TYPE_VALID`.
    pub const TYPE_VALID: u32 = 0x2;
    /// `FW_DBG_TRACE`.
    pub const FW_DBG_TRACE: u32 = 0x10;
    /// `FW_BIN_DBG_TRACE`.
    pub const FW_BIN_DBG_TRACE: u32 = 0x20;
    /// `NEXT_BS_OFFSET` (Linux `BNXT_CTX_MEM_PERSIST`).
    pub const NEXT_BS_OFFSET: u32 = 0x40;
}

/// `FUNC_BACKING_STORE_CFG_REQ_ENABLES_*`.
pub mod cfg_enables {
    /// `QP`.
    pub const QP: u32 = 0x1;
    /// `SRQ`.
    pub const SRQ: u32 = 0x2;
    /// `CQ`.
    pub const CQ: u32 = 0x4;
    /// `VNIC`.
    pub const VNIC: u32 = 0x8;
    /// `STAT`.
    pub const STAT: u32 = 0x10;
    /// `TQM_SP`; `TQM_RING0`..`TQM_RING7` are the next eight bits.
    pub const TQM_SP: u32 = 0x20;
    /// `MRAV`.
    pub const MRAV: u32 = 0x4000;
    /// `TIM`.
    pub const TIM: u32 = 0x8000;
    /// `QP_FAST_QPMD`.
    pub const QP_FAST_QPMD: u32 = 0x20_0000;
    /// `FUNC_BACKING_STORE_CFG_REQ_DFLT_ENABLES`.
    pub const DFLT: u32 = QP | SRQ | CQ | VNIC | STAT;
}

/// `FUNC_BACKING_STORE_CFG_REQ_FLAGS_MRAV_RESERVATION_SPLIT`.
pub const CFG_FLAGS_MRAV_RESERVATION_SPLIT: u32 = 0x2;
/// `FUNC_BACKING_STORE_CFG_V2_REQ_FLAGS_BS_CFG_ALL_DONE`.
pub const CFG_V2_FLAGS_ALL_DONE: u32 = 0x2;
/// `BNXT_BACKING_STORE_CFG_LEGACY_LEN`: what Linux sends when the firmware's
/// `max_ext_req_len` is shorter than the full request.
pub const CFG_LEGACY_LEN: usize = 256;
/// `BNXT_MAX_SPLIT_ENTRY`.
pub const MAX_SPLIT: usize = 4;
/// `BNXT_MAX_TQM_FP_RINGS`.
pub const MAX_TQM_FP_RINGS: u8 = 8;

/// The `*_pg_size_*_lvl` byte (`bnxt_hwrm_set_pg_attr()`): 4 KiB pages
/// (`PG_4K`, zero, in the high nibble) and the page-table depth in the
/// low nibble (`LVL_0`/`LVL_1`/`LVL_2`).
#[must_use]
pub const fn pg_attr(depth: u8) -> u8 {
    match depth {
        0 => 0,
        1 => 1,
        _ => 2,
    }
}

/// One context type's capabilities, from either QCAPS form (Linux
/// `struct bnxt_ctx_mem_type`). The per-type counts Linux keeps in a union
/// with `split[]` are `split[]` here: QP `[l2, qp1, fast_qpmd]`, SRQ, CQ
/// and VNIC `[l2]`, MRAV `[av, units]`; QCAPS_V2 reports them in its split
/// entries at those positions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CtxCaps {
    /// The firmware wants this type (`TYPE_VALID`; always for the legacy
    /// form's types).
    pub valid: bool,
    /// `entry_size`.
    pub entry_size: u16,
    /// `flags` (QCAPS_V2).
    pub flags: u32,
    /// `instance_bit_map`: one page table per set bit (zero: one).
    pub instance_bmap: u32,
    /// The byte written into every entry (`bnxt_init_ctx_initializer()`;
    /// zero: none).
    pub init_value: u8,
    /// Where in each entry, in bytes; [`INIT_WHOLE`] fills the pages.
    pub init_offset: u16,
    /// `entry_multiple`: counts are rounded up to it (zero: none).
    pub entry_multiple: u8,
    /// `min_entries`.
    pub min_entries: u32,
    /// `max_entries`.
    pub max_entries: u32,
    /// `subtype_valid_cnt` (QCAPS_V2; how many `split` entries CFG_V2 sends).
    pub split_cnt: u8,
    /// The split entries.
    pub split: [u32; MAX_SPLIT],
}

/// `BNXT_CTX_INIT_INVALID_OFFSET`: no per-entry offset, fill everything.
pub const INIT_WHOLE: u16 = 0xffff;

impl CtxCaps {
    /// `bnxt_init_ctx_initializer()`: the value applies (at `off` dwords)
    /// only when the firmware's mask says so.
    #[must_use]
    pub const fn with_init(mut self, value: u8, off: u8, set: bool) -> Self {
        if set {
            self.init_value = value;
            self.init_offset = off as u16 * 4;
        } else {
            self.init_value = 0;
            self.init_offset = INIT_WHOLE;
        }
        self
    }

    /// Page tables this type needs (`hweight32(instance_bmap)`, or one).
    #[must_use]
    pub const fn instances(&self) -> u32 {
        if self.instance_bmap == 0 {
            1
        } else {
            self.instance_bmap.count_ones()
        }
    }
}

/// HWRM_FUNC_BACKING_STORE_QCAPS (`bnxt_hwrm_func_backing_store_qcaps()`,
/// sent silently).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncBackingStoreQcaps;

/// What the legacy QCAPS reported, per Linux's reading of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BsCaps {
    /// QP.
    pub qp: CtxCaps,
    /// SRQ.
    pub srq: CtxCaps,
    /// CQ.
    pub cq: CtxCaps,
    /// VNIC (`max_entries` is VNICs plus ring-table entries).
    pub vnic: CtxCaps,
    /// Statistics.
    pub stat: CtxCaps,
    /// TQM rings (slow and fast path share the shape).
    pub tqm: CtxCaps,
    /// MR/AV.
    pub mrav: CtxCaps,
    /// Timers.
    pub tim: CtxCaps,
    /// `tqm_fp_rings_count` as reported (zero: one per CoS queue).
    pub tqm_fp_rings: u8,
}

impl Command for FuncBackingStoreQcaps {
    const REQ_TYPE: u16 = req_type::FUNC_BACKING_STORE_QCAPS;
    const LEN: usize = 0x10;
    type Output = BsCaps;
    fn encode(&self, _: &mut Req<'_>) {}
    fn decode(s: &impl ByteSource) -> BsCaps {
        let init_val = s.u8_at(0x47);
        let mask = s.u16_at(0x48);
        let bit = |i: u16| mask & (1 << i) != 0;
        let base = CtxCaps {
            valid: true,
            ..CtxCaps::default()
        };
        let qp = CtxCaps {
            max_entries: s.u32_at(0x08),
            split: [
                u32::from(s.u16_at(0x0e)),
                u32::from(s.u16_at(0x0c)),
                u32::from(s.u16_at(0x60)),
                0,
            ],
            entry_size: s.u16_at(0x10),
            ..base
        }
        .with_init(init_val, s.u8_at(0x4a), bit(0));
        let srq = CtxCaps {
            split: [u32::from(s.u16_at(0x12)), 0, 0, 0],
            max_entries: s.u32_at(0x14),
            entry_size: s.u16_at(0x18),
            ..base
        }
        .with_init(init_val, s.u8_at(0x4b), bit(1));
        let cq = CtxCaps {
            split: [u32::from(s.u16_at(0x1a)), 0, 0, 0],
            max_entries: s.u32_at(0x1c),
            entry_size: s.u16_at(0x20),
            ..base
        }
        .with_init(init_val, s.u8_at(0x4c), bit(2));
        let vnics = u32::from(s.u16_at(0x22));
        let vnic = CtxCaps {
            split: [vnics, 0, 0, 0],
            max_entries: vnics + u32::from(s.u16_at(0x24)),
            entry_size: s.u16_at(0x26),
            ..base
        }
        .with_init(init_val, s.u8_at(0x4d), bit(3));
        let stat = CtxCaps {
            max_entries: s.u32_at(0x28),
            entry_size: s.u16_at(0x2c),
            ..base
        }
        .with_init(init_val, s.u8_at(0x4f), bit(4));
        let mult = s.u8_at(0x46);
        let tqm = CtxCaps {
            entry_size: s.u16_at(0x2e),
            min_entries: s.u32_at(0x30),
            max_entries: s.u32_at(0x34),
            entry_multiple: if mult == 0 { 1 } else { mult },
            init_offset: INIT_WHOLE,
            ..base
        };
        let mrav = CtxCaps {
            max_entries: s.u32_at(0x38),
            entry_size: s.u16_at(0x3c),
            split: [0, u32::from(s.u16_at(0x44)), 0, 0],
            ..base
        }
        .with_init(init_val, s.u8_at(0x50), bit(5));
        let tim = CtxCaps {
            entry_size: s.u16_at(0x3e),
            max_entries: s.u32_at(0x40),
            init_offset: INIT_WHOLE,
            ..base
        };
        BsCaps {
            qp,
            srq,
            cq,
            vnic,
            stat,
            tqm,
            mrav,
            tim,
            tqm_fp_rings: s.u8_at(0x4e),
        }
    }
}

/// HWRM_FUNC_BACKING_STORE_QCAPS_V2 for one context type
/// (`bnxt_hwrm_func_backing_store_qcaps_v2()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncBackingStoreQcapsV2 {
    /// `type`.
    pub ctx_type: u16,
}

/// What QCAPS_V2 reported for one type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BsCapsV2 {
    /// `type`.
    pub ctx_type: u16,
    /// The type's capabilities.
    pub caps: CtxCaps,
    /// `next_valid_type`.
    pub next_valid_type: u16,
}

impl Command for FuncBackingStoreQcapsV2 {
    const REQ_TYPE: u16 = req_type::FUNC_BACKING_STORE_QCAPS_V2;
    const LEN: usize = 0x18;
    type Output = BsCapsV2;
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, self.ctx_type);
    }
    fn decode(s: &impl ByteSource) -> BsCapsV2 {
        let flags = s.u32_at(0x0c);
        let cnt = s.u8_at(0x22).min(MAX_SPLIT as u8);
        let mut split = [0u32; MAX_SPLIT];
        let mut i = 0;
        while i < cnt as usize {
            split[i] = s.u32_at(0x24 + 4 * i);
            i += 1;
        }
        let caps = CtxCaps {
            valid: flags & v2_flags::TYPE_VALID != 0,
            entry_size: s.u16_at(0x0a),
            flags,
            instance_bmap: s.u32_at(0x10),
            init_value: 0,
            init_offset: INIT_WHOLE,
            entry_multiple: s.u8_at(0x16),
            min_entries: s.u32_at(0x1c),
            max_entries: s.u32_at(0x18),
            split_cnt: cnt,
            split,
        }
        .with_init(
            s.u8_at(0x14),
            s.u8_at(0x15),
            flags & v2_flags::ENABLE_CTX_KIND_INIT != 0,
        );
        BsCapsV2 {
            ctx_type: s.u16_at(0x08),
            caps,
            next_valid_type: s.u16_at(0x20),
        }
    }
}

/// Where one context table is (`bnxt_hwrm_set_pg_attr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PgDir {
    /// The `*_pg_size_*_lvl` byte ([`pg_attr`]).
    pub attr: u8,
    /// `*_page_dir`: the top page table, or the only page at level 0.
    pub dir: u64,
    /// `*_num_entries`.
    pub entries: u32,
}

/// Slots of [`FuncBackingStoreCfg::tqm`]: the slow-path ring then fast-path
/// rings 0..7 (Linux `BNXT_MAX_TQM_RINGS`).
pub const TQM_SLOTS: usize = 1 + MAX_TQM_FP_RINGS as usize;

/// HWRM_FUNC_BACKING_STORE_CFG (`bnxt_hwrm_func_backing_store_cfg()`): a
/// field is the firmware's only when its enable bit is set.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncBackingStoreCfg {
    /// Send [`CFG_LEGACY_LEN`] bytes: the firmware's `max_ext_req_len` is
    /// shorter than the request.
    pub legacy_len: bool,
    /// `flags`.
    pub flags: u32,
    /// `enables` ([`cfg_enables`]).
    pub enables: u32,
    /// QP table, `qp_num_qp1_entries`, `qp_num_l2_entries`,
    /// `qp_num_fast_qpmd_entries`, `qp_entry_size`.
    pub qp: PgDir,
    /// QP1 entries.
    pub qp_qp1: u16,
    /// L2 QP entries.
    pub qp_l2: u16,
    /// Fast QPMD entries.
    pub qp_fast_qpmd: u16,
    /// QP entry size.
    pub qp_entry_size: u16,
    /// SRQ table.
    pub srq: PgDir,
    /// `srq_num_l2_entries`.
    pub srq_l2: u16,
    /// SRQ entry size.
    pub srq_entry_size: u16,
    /// CQ table.
    pub cq: PgDir,
    /// `cq_num_l2_entries`.
    pub cq_l2: u16,
    /// CQ entry size.
    pub cq_entry_size: u16,
    /// VNIC table (`entries` unused: the VNIC fields are the two below).
    pub vnic: PgDir,
    /// `vnic_num_vnic_entries`.
    pub vnic_vnics: u16,
    /// `vnic_num_ring_table_entries`.
    pub vnic_ring_tables: u16,
    /// VNIC entry size.
    pub vnic_entry_size: u16,
    /// Statistics table.
    pub stat: PgDir,
    /// Statistics entry size.
    pub stat_entry_size: u16,
    /// TQM tables: slow path, then fast-path rings 0..7.
    pub tqm: [PgDir; TQM_SLOTS],
    /// TQM entry size.
    pub tqm_entry_size: u16,
    /// MR/AV table.
    pub mrav: PgDir,
    /// MR/AV entry size.
    pub mrav_entry_size: u16,
    /// Timer table.
    pub tim: PgDir,
    /// Timer entry size.
    pub tim_entry_size: u16,
}

/// Offsets of FUNC_BACKING_STORE_CFG's fields (`hsi.h`).
pub mod cfg_off {
    /// `flags`.
    pub const FLAGS: usize = 0x10;
    /// `enables`.
    pub const ENABLES: usize = 0x14;
    /// `qpc_pg_size_qpc_lvl`; the sixteen attribute bytes follow in the
    /// order QP, SRQ, CQ, VNIC, STAT, TQM SP, TQM rings 0..7, MRAV, TIM.
    pub const ATTR: usize = 0x18;
    /// `qpc_page_dir`; sixteen `__le64` in the same order.
    pub const DIR: usize = 0x28;
    /// `qp_num_entries`; fifteen `__le32`: QP, SRQ, CQ, STAT, TQM SP, TQM
    /// rings 0..7, MRAV, TIM (no VNIC).
    pub const NUM: usize = 0xa8;
    /// `qp_num_qp1_entries`.
    pub const QP_QP1: usize = 0xe4;
    /// `qp_num_l2_entries`.
    pub const QP_L2: usize = 0xe6;
    /// `qp_entry_size`.
    pub const QP_ES: usize = 0xe8;
    /// `srq_num_l2_entries`.
    pub const SRQ_L2: usize = 0xea;
    /// `srq_entry_size`.
    pub const SRQ_ES: usize = 0xec;
    /// `cq_num_l2_entries`.
    pub const CQ_L2: usize = 0xee;
    /// `cq_entry_size`.
    pub const CQ_ES: usize = 0xf0;
    /// `vnic_num_vnic_entries`.
    pub const VNIC_VNICS: usize = 0xf2;
    /// `vnic_num_ring_table_entries`.
    pub const VNIC_RINGS: usize = 0xf4;
    /// `vnic_entry_size`.
    pub const VNIC_ES: usize = 0xf6;
    /// `stat_entry_size`.
    pub const STAT_ES: usize = 0xf8;
    /// `tqm_entry_size`.
    pub const TQM_ES: usize = 0xfa;
    /// `mrav_entry_size`.
    pub const MRAV_ES: usize = 0xfc;
    /// `tim_entry_size`.
    pub const TIM_ES: usize = 0xfe;
    /// `qp_num_fast_qpmd_entries`.
    pub const QP_FAST_QPMD: usize = 0x14e;
    /// Attribute / directory slot of each table.
    pub const SLOT_QP: usize = 0;
    /// SRQ.
    pub const SLOT_SRQ: usize = 1;
    /// CQ.
    pub const SLOT_CQ: usize = 2;
    /// VNIC.
    pub const SLOT_VNIC: usize = 3;
    /// STAT.
    pub const SLOT_STAT: usize = 4;
    /// TQM slow path; fast-path ring `i` is `SLOT_TQM + 1 + i`.
    pub const SLOT_TQM: usize = 5;
    /// MRAV.
    pub const SLOT_MRAV: usize = 14;
    /// TIM.
    pub const SLOT_TIM: usize = 15;
    /// `num_entries` slot of a table slot (VNIC has none).
    #[must_use]
    pub const fn num_slot(slot: usize) -> Option<usize> {
        match slot {
            0..=2 => Some(slot),
            3 => None,
            _ => Some(slot - 1),
        }
    }
}

impl FuncBackingStoreCfg {
    fn put(r: &mut Req<'_>, slot: usize, p: &PgDir) {
        r.u8(cfg_off::ATTR + slot, p.attr);
        r.u64(cfg_off::DIR + 8 * slot, p.dir);
        if let Some(n) = cfg_off::num_slot(slot) {
            r.u32(cfg_off::NUM + 4 * n, p.entries);
        }
    }
}

impl Command for FuncBackingStoreCfg {
    const REQ_TYPE: u16 = req_type::FUNC_BACKING_STORE_CFG;
    /// `sizeof(struct hwrm_func_backing_store_cfg_input)`.
    const LEN: usize = 0x150;
    fn req_len(&self) -> usize {
        if self.legacy_len {
            CFG_LEGACY_LEN
        } else {
            Self::LEN
        }
    }
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        use cfg_enables as en;
        let e = self.enables;
        r.u32(cfg_off::FLAGS, self.flags);
        r.u32(cfg_off::ENABLES, e);
        if e & en::QP != 0 {
            Self::put(r, cfg_off::SLOT_QP, &self.qp);
            r.u16(cfg_off::QP_QP1, self.qp_qp1);
            r.u16(cfg_off::QP_L2, self.qp_l2);
            r.u16(cfg_off::QP_ES, self.qp_entry_size);
            if e & en::QP_FAST_QPMD != 0 && r.0.len() > cfg_off::QP_FAST_QPMD + 1 {
                r.u16(cfg_off::QP_FAST_QPMD, self.qp_fast_qpmd);
            }
        }
        if e & en::SRQ != 0 {
            Self::put(r, cfg_off::SLOT_SRQ, &self.srq);
            r.u16(cfg_off::SRQ_L2, self.srq_l2);
            r.u16(cfg_off::SRQ_ES, self.srq_entry_size);
        }
        if e & en::CQ != 0 {
            Self::put(r, cfg_off::SLOT_CQ, &self.cq);
            r.u16(cfg_off::CQ_L2, self.cq_l2);
            r.u16(cfg_off::CQ_ES, self.cq_entry_size);
        }
        if e & en::VNIC != 0 {
            Self::put(r, cfg_off::SLOT_VNIC, &self.vnic);
            r.u16(cfg_off::VNIC_VNICS, self.vnic_vnics);
            r.u16(cfg_off::VNIC_RINGS, self.vnic_ring_tables);
            r.u16(cfg_off::VNIC_ES, self.vnic_entry_size);
        }
        if e & en::STAT != 0 {
            Self::put(r, cfg_off::SLOT_STAT, &self.stat);
            r.u16(cfg_off::STAT_ES, self.stat_entry_size);
        }
        if e & en::MRAV != 0 {
            Self::put(r, cfg_off::SLOT_MRAV, &self.mrav);
            r.u16(cfg_off::MRAV_ES, self.mrav_entry_size);
        }
        if e & en::TIM != 0 {
            Self::put(r, cfg_off::SLOT_TIM, &self.tim);
            r.u16(cfg_off::TIM_ES, self.tim_entry_size);
        }
        for (i, t) in self.tqm.iter().enumerate() {
            if e & (en::TQM_SP << i) != 0 {
                r.u16(cfg_off::TQM_ES, self.tqm_entry_size);
                Self::put(r, cfg_off::SLOT_TQM + i, t);
            }
        }
    }
    fn decode(_: &impl ByteSource) {}
}

/// HWRM_FUNC_BACKING_STORE_CFG_V2 for one instance of one type
/// (`bnxt_hwrm_func_backing_store_cfg_v2()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FuncBackingStoreCfgV2 {
    /// `type`.
    pub ctx_type: u16,
    /// `instance`: the bit of `instance_bit_map`.
    pub instance: u16,
    /// `flags` ([`CFG_V2_FLAGS_ALL_DONE`] on the last).
    pub flags: u32,
    /// The table.
    pub pg: PgDir,
    /// `entry_size`.
    pub entry_size: u16,
    /// `subtype_valid_cnt`.
    pub split_cnt: u8,
    /// `split_entry_0..3`.
    pub split: [u32; MAX_SPLIT],
}

impl Command for FuncBackingStoreCfgV2 {
    const REQ_TYPE: u16 = req_type::FUNC_BACKING_STORE_CFG_V2;
    const LEN: usize = 0x40;
    type Output = ();
    fn encode(&self, r: &mut Req<'_>) {
        r.u16(0x10, self.ctx_type);
        r.u16(0x12, self.instance);
        r.u32(0x14, self.flags);
        r.u64(0x18, self.pg.dir);
        r.u32(0x20, self.pg.entries);
        r.u16(0x24, self.entry_size);
        r.u8(0x26, self.pg.attr);
        let n = (self.split_cnt as usize).min(MAX_SPLIT);
        r.u8(0x27, n as u8);
        for (i, s) in self.split.iter().take(n).enumerate() {
            r.u32(0x28 + 4 * i, *s);
        }
    }
    fn decode(_: &impl ByteSource) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn enc<C: Command>(c: &C) -> std::vec::Vec<u8> {
        let mut b = std::vec![0u8; c.req_len()];
        c.encode(&mut Req(&mut b));
        b
    }
    fn le16(b: &[u8], o: usize) -> u16 {
        u16::from_le_bytes([b[o], b[o + 1]])
    }
    fn le32(b: &[u8], o: usize) -> u32 {
        u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
    }
    fn le64(b: &[u8], o: usize) -> u64 {
        u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
    }

    #[test]
    fn qcaps_decodes_at_hsi_offsets() {
        let mut r = [0u8; 0x68];
        let mut w16 = |o: usize, v: u16| r[o..o + 2].copy_from_slice(&v.to_le_bytes());
        w16(0x0c, 2); // qp1
        w16(0x0e, 16); // l2 qps
        w16(0x10, 0x200);
        w16(0x22, 8); // vnics
        w16(0x24, 8); // ring tables
        w16(0x48, 0x1 | 0x8); // init QP and VNIC
        w16(0x60, 5);
        r[0x08..0x0c].copy_from_slice(&256u32.to_le_bytes());
        r[0x46] = 0;
        r[0x47] = 0xab;
        r[0x4a] = 3;
        r[0x4d] = 1;
        r[0x4e] = 4;
        let c = FuncBackingStoreQcaps::decode(&&r[..]);
        assert_eq!(c.qp.max_entries, 256);
        assert_eq!(c.qp.split[..3], [16, 2, 5]);
        assert_eq!((c.qp.init_value, c.qp.init_offset), (0xab, 12));
        assert_eq!((c.srq.init_value, c.srq.init_offset), (0, INIT_WHOLE));
        assert_eq!((c.vnic.max_entries, c.vnic.split[0]), (16, 8));
        assert_eq!(c.vnic.init_offset, 4);
        assert_eq!(c.tqm.entry_multiple, 1);
        assert_eq!(c.tqm_fp_rings, 4);
    }

    #[test]
    fn qcaps_v2_decodes_its_split_entries() {
        let mut r = [0u8; 0x38];
        r[0x08..0x0a].copy_from_slice(&6u16.to_le_bytes());
        r[0x0a..0x0c].copy_from_slice(&0x20u16.to_le_bytes());
        r[0x0c..0x10].copy_from_slice(&(v2_flags::TYPE_VALID | 1).to_le_bytes());
        r[0x10..0x14].copy_from_slice(&0xffu32.to_le_bytes());
        r[0x14] = 0x5a;
        r[0x15] = 2;
        r[0x18..0x1c].copy_from_slice(&4096u32.to_le_bytes());
        r[0x20..0x22].copy_from_slice(&0xeu16.to_le_bytes());
        r[0x22] = 9;
        r[0x24..0x28].copy_from_slice(&7u32.to_le_bytes());
        let c = FuncBackingStoreQcapsV2::decode(&&r[..]);
        assert_eq!(c.ctx_type, 6);
        assert_eq!(c.next_valid_type, 0xe);
        assert!(c.caps.valid);
        assert_eq!(c.caps.instances(), 8);
        assert_eq!(c.caps.split_cnt, 4);
        assert_eq!(c.caps.split[0], 7);
        assert_eq!((c.caps.init_value, c.caps.init_offset), (0x5a, 8));
    }

    #[test]
    fn cfg_lands_at_hsi_offsets() {
        let pg = |attr, dir, entries| PgDir { attr, dir, entries };
        let mut c = FuncBackingStoreCfg {
            enables: cfg_enables::DFLT | cfg_enables::TQM_SP | (cfg_enables::TQM_SP << 2),
            qp: pg(1, 0x1000, 18),
            qp_l2: 16,
            qp_qp1: 2,
            qp_entry_size: 0x200,
            vnic: pg(1, 0x5000, 0),
            vnic_vnics: 8,
            vnic_ring_tables: 8,
            stat: pg(1, 0x6000, 32),
            ..FuncBackingStoreCfg::default()
        };
        c.tqm[0] = pg(2, 0x7000, 64);
        c.tqm[2] = pg(2, 0x9000, 32);
        c.tqm_entry_size = 16;
        let b = enc(&c);
        assert_eq!(b.len(), 0x150);
        assert_eq!(le32(&b, 0x14), 0x1f | 0x20 | 0x80);
        assert_eq!(b[0x18], 1);
        assert_eq!(le64(&b, 0x28), 0x1000);
        assert_eq!(le32(&b, 0xa8), 18);
        assert_eq!(le16(&b, 0xe6), 16);
        assert_eq!(le16(&b, 0xe4), 2);
        assert_eq!(le64(&b, 0x40), 0x5000);
        assert_eq!(le16(&b, 0xf2), 8);
        assert_eq!(le32(&b, 0xb4), 32); // stat_num_entries
        assert_eq!(b[0x1d], 2); // tqm_sp
        assert_eq!(le64(&b, 0x50), 0x7000);
        assert_eq!(le32(&b, 0xb8), 64);
        assert_eq!(b[0x1f], 2); // ring 1
        assert_eq!(le64(&b, 0x60), 0x9000);
        assert_eq!(le32(&b, 0xc0), 32);
        assert_eq!(le16(&b, 0xfa), 16);
        c.legacy_len = true;
        c.enables |= cfg_enables::QP_FAST_QPMD;
        c.qp_fast_qpmd = 3;
        assert_eq!(enc(&c).len(), CFG_LEGACY_LEN);
    }

    #[test]
    fn cfg_v2_lands_at_hsi_offsets() {
        let c = FuncBackingStoreCfgV2 {
            ctx_type: 6,
            instance: 3,
            flags: CFG_V2_FLAGS_ALL_DONE,
            pg: PgDir {
                attr: 2,
                dir: 0x00ab_c000,
                entries: 64,
            },
            entry_size: 16,
            split_cnt: 2,
            split: [5, 6, 7, 8],
        };
        let b = enc(&c);
        assert_eq!((le16(&b, 0x10), le16(&b, 0x12)), (6, 3));
        assert_eq!(le32(&b, 0x14), 2);
        assert_eq!(le64(&b, 0x18), 0x00ab_c000);
        assert_eq!(le32(&b, 0x20), 64);
        assert_eq!(le16(&b, 0x24), 16);
        assert_eq!((b[0x26], b[0x27]), (2, 2));
        assert_eq!((le32(&b, 0x28), le32(&b, 0x2c), le32(&b, 0x30)), (5, 6, 0));
    }
}
