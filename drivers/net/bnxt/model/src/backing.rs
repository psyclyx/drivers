//! The firmware's backing store (context memory in host pages): what
//! FUNC_BACKING_STORE_QCAPS / QCAPS_V2 report, and the checks CFG / CFG_V2
//! make before the firmware takes the tables. Written from `hsi.h`
//! offsets, independently of the driver's codecs.
//!
//! A table is accepted only when its entry size is the reported one, its
//! entry count is within `[min, max]`, its page size is 4 KiB, its level
//! is 0, 1 or 2 with every page-table entry `PTU_PTE_VALID` (and no ring
//! `LAST` bits), the pages reach the bytes the entries need, no page is
//! used twice across the whole configuration, and every entry of the
//! first data page carries the initial value the firmware asked for.

use std::collections::BTreeSet;

use hw::BusAddr;
use sim::Ctx;

/// `FUNC_BACKING_STORE_QCAPS_V2_RESP_FLAGS_*`.
const TYPE_VALID: u32 = 0x2;
const ENABLE_CTX_KIND_INIT: u32 = 0x1;
const FW_DBG_TRACE: u32 = 0x10;
/// The initial value the model asks for in QP and VNIC contexts.
pub const INIT_VALUE: u8 = 0xa5;

/// One context type as the model's firmware describes it.
#[derive(Debug, Clone, Copy)]
pub struct TypeCaps {
    /// `hsi.h` type.
    pub ty: u16,
    /// Entry size.
    pub es: u16,
    /// Minimum entries.
    pub min: u32,
    /// Maximum entries.
    pub max: u32,
    /// `entry_multiple`.
    pub mult: u8,
    /// Split entries (QP: L2, QP1, fast QPMD; SRQ/CQ/VNIC: L2).
    pub split: [u32; 4],
    /// Valid split entries.
    pub split_cnt: u8,
    /// `instance_bit_map`.
    pub bmap: u32,
    /// Initial value at this dword offset.
    pub init_dw: Option<u8>,
    /// A firmware trace buffer (V2 only; the driver may skip it).
    pub trace: bool,
}

const fn t(ty: u16, es: u16, min: u32, max: u32) -> TypeCaps {
    TypeCaps {
        ty,
        es,
        min,
        max,
        mult: 0,
        split: [0; 4],
        split_cnt: 0,
        bmap: 0,
        init_dw: None,
        trace: false,
    }
}

/// The types, in `hsi.h` order: QP, SRQ, CQ, VNIC, STAT, SP TQM, FP TQM
/// (`fp_rings` instances), with RoCE MR/AV and TIM, and on V2 an SRT
/// firmware trace buffer.
#[must_use]
pub fn types(roce: bool, fp_rings: u8, v2: bool) -> Vec<TypeCaps> {
    let tqm = TypeCaps {
        mult: 8,
        ..t(5, 16, 32, 1024)
    };
    let mut v = vec![
        TypeCaps {
            split: [16, 2, 0, 0],
            split_cnt: 3,
            init_dw: Some(2),
            ..t(0, 0x200, 0, 128)
        },
        TypeCaps {
            split: [16, 0, 0, 0],
            split_cnt: 1,
            ..t(1, 0x40, 0, 64)
        },
        TypeCaps {
            split: [32, 0, 0, 0],
            split_cnt: 1,
            ..t(2, 0x40, 0, 128)
        },
        TypeCaps {
            split: [8, 0, 0, 0],
            split_cnt: 1,
            init_dw: Some(1),
            ..t(3, 0x100, 0, 16)
        },
        t(4, 0x100, 0, 32),
        tqm,
        TypeCaps {
            ty: 6,
            bmap: (1u32 << fp_rings) - 1,
            ..tqm
        },
    ];
    if roce {
        v.push(t(0xe, 0x40, 0, 256));
        v.push(t(0xf, 16, 0, 64));
    }
    if v2 {
        v.push(TypeCaps {
            trace: true,
            ..t(0x1e, 0x40, 0, 64)
        });
    }
    v
}

fn w16(r: &mut [u8], o: usize, v: u16) {
    r[o..o + 2].copy_from_slice(&v.to_le_bytes());
}
fn w32(r: &mut [u8], o: usize, v: u32) {
    r[o..o + 4].copy_from_slice(&v.to_le_bytes());
}

/// The legacy QCAPS response (`hwrm_func_backing_store_qcaps_output`).
#[must_use]
pub fn qcaps(ts: &[TypeCaps]) -> Vec<u8> {
    let mut r = vec![0u8; 0x68];
    let by = |ty: u16| ts.iter().find(|c| c.ty == ty).copied();
    let mut mask = 0u16;
    if let Some(c) = by(0) {
        w32(&mut r, 0x08, c.max);
        w16(&mut r, 0x0c, c.split[1] as u16);
        w16(&mut r, 0x0e, c.split[0] as u16);
        w16(&mut r, 0x10, c.es);
        if let Some(d) = c.init_dw {
            mask |= 1;
            r[0x4a] = d;
        }
    }
    if let Some(c) = by(1) {
        w16(&mut r, 0x12, c.split[0] as u16);
        w32(&mut r, 0x14, c.max);
        w16(&mut r, 0x18, c.es);
    }
    if let Some(c) = by(2) {
        w16(&mut r, 0x1a, c.split[0] as u16);
        w32(&mut r, 0x1c, c.max);
        w16(&mut r, 0x20, c.es);
    }
    if let Some(c) = by(3) {
        w16(&mut r, 0x22, c.split[0] as u16);
        w16(&mut r, 0x24, (c.max - c.split[0]) as u16);
        w16(&mut r, 0x26, c.es);
        if let Some(d) = c.init_dw {
            mask |= 0x8;
            r[0x4d] = d;
        }
    }
    if let Some(c) = by(4) {
        w32(&mut r, 0x28, c.max);
        w16(&mut r, 0x2c, c.es);
    }
    if let Some(c) = by(5) {
        w16(&mut r, 0x2e, c.es);
        w32(&mut r, 0x30, c.min);
        w32(&mut r, 0x34, c.max);
        r[0x46] = c.mult;
    }
    if let Some(c) = by(0xe) {
        w32(&mut r, 0x38, c.max);
        w16(&mut r, 0x3c, c.es);
    }
    if let Some(c) = by(0xf) {
        w16(&mut r, 0x3e, c.es);
        w32(&mut r, 0x40, c.max);
    }
    r[0x47] = INIT_VALUE;
    w16(&mut r, 0x48, mask);
    // tqm_fp_rings_count zero: one per CoS queue.
    r[0x4e] = 0;
    r
}

/// The QCAPS_V2 response for `ty` (`hwrm_func_backing_store_qcaps_v2_output`).
#[must_use]
pub fn qcaps_v2(ts: &[TypeCaps], ty: u16) -> Vec<u8> {
    let mut r = vec![0u8; 0x38];
    w16(&mut r, 0x08, ty);
    let next = ts.iter().map(|c| c.ty).find(|&x| x > ty).unwrap_or(0xffff);
    w16(&mut r, 0x20, next);
    let Some(c) = ts.iter().find(|c| c.ty == ty) else {
        return r;
    };
    let mut flags = TYPE_VALID;
    if c.init_dw.is_some() {
        flags |= ENABLE_CTX_KIND_INIT;
        r[0x14] = INIT_VALUE;
        r[0x15] = c.init_dw.unwrap_or(0);
    }
    if c.trace {
        flags |= FW_DBG_TRACE;
    }
    w16(&mut r, 0x0a, c.es);
    w32(&mut r, 0x0c, flags);
    w32(&mut r, 0x10, c.bmap);
    r[0x16] = c.mult;
    w32(&mut r, 0x18, c.max);
    w32(&mut r, 0x1c, c.min);
    r[0x22] = c.split_cnt;
    for (i, s) in c.split.iter().enumerate() {
        w32(&mut r, 0x24 + 4 * i, *s);
    }
    r
}

fn read64(cx: &Ctx, a: u64) -> u64 {
    let mut b = [0u8; 8];
    cx.read(BusAddr(a), &mut b);
    u64::from_le_bytes(b)
}

/// Check one table the host handed over; record its pages in `seen`.
pub fn check_table(
    cx: &Ctx,
    c: &TypeCaps,
    attr: u8,
    dir: u64,
    entries: u32,
    es: u16,
    seen: &mut BTreeSet<u64>,
) -> Result<(), &'static str> {
    if es != c.es {
        return Err("entry size");
    }
    if entries < c.min || entries > c.max || entries == 0 {
        return Err("entry count");
    }
    if attr & 0xf0 != 0 {
        return Err("page size");
    }
    let pages = (u64::from(entries) * u64::from(es)).div_ceil(4096);
    let mut take = |a: u64| {
        if !a.is_multiple_of(4096) || !seen.insert(a) {
            Err("page reused or misaligned")
        } else {
            Ok(())
        }
    };
    let pte = |e: u64| {
        if e & 1 == 0 || e & 6 != 0 {
            Err("page table entry")
        } else {
            Ok(e & !0xfff)
        }
    };
    let mut data = Vec::new();
    match attr & 0xf {
        0 => {
            if pages != 1 {
                return Err("level 0 with more than a page");
            }
            data.push(dir);
        }
        1 => {
            if pages > 512 {
                return Err("level 1 past one table");
            }
            take(dir)?;
            for i in 0..pages {
                data.push(pte(read64(cx, dir + 8 * i))?);
            }
        }
        2 => {
            take(dir)?;
            let tables = pages.div_ceil(512);
            for t in 0..tables {
                let tbl = pte(read64(cx, dir + 8 * t))?;
                take(tbl)?;
                let n = (pages - t * 512).min(512);
                for i in 0..n {
                    data.push(pte(read64(cx, tbl + 8 * i))?);
                }
            }
        }
        _ => return Err("level"),
    }
    for &d in &data {
        take(d)?;
    }
    if let Some(dw) = c.init_dw {
        let off = u64::from(dw) * 4;
        let mut i = 0u64;
        while i + off < 4096 && i < u64::from(entries) * u64::from(es) {
            let mut b = [0u8; 1];
            cx.read(BusAddr(data[0] + i + off), &mut b);
            if b[0] != INIT_VALUE {
                return Err("context not initialised");
            }
            i += u64::from(es);
        }
    }
    Ok(())
}
