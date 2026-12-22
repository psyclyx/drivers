//! Kani harnesses for the pure functions: completion validity across
//! wraps, every doorbell format, BD encodings, the HWRM response
//! classification and channel geometry, ring memory layout, firmware
//! register locations and status classes.

use crate::ctrl::{Timeouts, command_bound, dsecs};
use crate::hwrm::{Geometry, RESP_OFF, WINDOW};
use crate::regs::{RegLoc, fw_status};
use crate::ring::{PAGE, PTE_LAST, PTE_NEXT_TO_LAST, PTE_VALID, mem_bytes, pages, pte};
use crate::wire::bd::{TxBdWord, first_flags, lhint, split_tx_opaque, tx, tx_bd, tx_opaque};
use crate::wire::cmpl::AsyncCmpl;
use crate::wire::cmpl::{is_valid, v_for};
use crate::wire::db::{
    DB_IDX_VALID, DB_IRQ_DIS, DB_KEY_CP, DB_KEY_RX, DBR_PATH_L2, DBR_VALID, DbFormat, DbOp, DbRing,
    DbValue, IDX_MASK, WideDb, encode,
};
use crate::wire::event::{AsyncEvent, reset_reason};
use crate::wire::hwrm::{HwrmErr, Progress, RespHeader, progress};

fn any_ring() -> DbRing {
    match kani::any::<u8>() % 4 {
        0 => DbRing::Tx,
        1 => DbRing::Rx,
        2 => DbRing::Cq,
        _ => DbRing::Nq,
    }
}

fn any_op() -> DbOp {
    match kani::any::<u8>() % 3 {
        0 => DbOp::Produce,
        1 => DbOp::Update,
        _ => DbOp::Arm {
            toggle: kani::any(),
        },
    }
}

/// The device's `n`th write is new to a consumer at raw `n`; what the slot
/// held one pass earlier, or the zeroed ring before any pass, is not.
#[kani::proof]
fn completion_validity_across_wraps() {
    let log: u32 = kani::any();
    kani::assume(log >= 1 && log <= 24);
    let size = 1u32 << log;
    let n: u32 = kani::any();
    assert!(is_valid(v_for(n, size), n, size));
    if n >= size {
        assert!(!is_valid(v_for(n - size, size), n, size));
    } else {
        assert!(!is_valid(false, n, size));
    }
    // Consecutive passes alternate.
    assert!(v_for(n, size) != v_for(n.wrapping_add(size), size));
}

/// Before P5: a 32-bit value whose low 24 bits are the masked index, whose
/// key is the ring's, and whose CP flags say update or arm.
#[kani::proof]
fn legacy_doorbells() {
    let log: u8 = kani::any();
    kani::assume(log >= 1 && log <= 16);
    let raw: u32 = kani::any();
    let ring = any_ring();
    let op = any_op();
    let double: bool = kani::any();
    let DbValue::Narrow(v) = encode(DbFormat::Legacy { double }, ring, kani::any(), log, raw, op)
    else {
        panic!("legacy doorbells are 32-bit")
    };
    assert_eq!(v & IDX_MASK, raw & ((1 << log) - 1));
    assert_eq!(v & (0x3 << 24), 0, "no epoch before P7");
    match ring {
        DbRing::Tx => assert_eq!(v >> 24, 0),
        DbRing::Rx => assert_eq!(v & 0xff00_0000, DB_KEY_RX),
        DbRing::Cq | DbRing::Nq => {
            assert_eq!(v & 0xf000_0000, DB_KEY_CP);
            assert!(v & DB_IDX_VALID != 0);
            assert_eq!(v & DB_IRQ_DIS == 0, matches!(op, DbOp::Arm { .. }));
        }
    }
}

/// P5 and P7: one 64-bit value with the xid, `DBR_PATH_L2`, the masked
/// index, `DBR_VALID` and the epoch (bit `log` of the raw index) on P7
/// only, the toggle only in a P7 CQ arm, and the type the ring and
/// operation call for.
#[kani::proof]
fn wide_doorbells() {
    let p7: bool = kani::any();
    let format = if p7 { DbFormat::P7 } else { DbFormat::P5 };
    let log: u8 = kani::any();
    kani::assume(log >= 1 && log <= 16);
    let raw: u32 = kani::any();
    let xid: u16 = kani::any();
    let ring = any_ring();
    let op = any_op();
    let DbValue::Wide(v) = encode(format, ring, xid, log, raw, op) else {
        panic!("P5+ doorbells are 64-bit")
    };
    let d = WideDb::decode(v);
    assert_eq!(d.xid, xid);
    assert_eq!(d.idx, raw & ((1 << log) - 1));
    assert!(v & DBR_PATH_L2 != 0);
    assert_eq!(v & DBR_VALID != 0, p7);
    assert_eq!(d.epoch, p7 && (raw >> log) & 1 == 1);
    let toggled = matches!((ring, op), (DbRing::Cq, DbOp::Arm { .. })) && p7;
    if !toggled {
        assert_eq!(d.toggle, 0);
    }
    if let (true, DbOp::Arm { toggle }) = (toggled, op) {
        assert_eq!(d.toggle, toggle & 3);
    }
    let ty = d.ty;
    match (ring, op) {
        (DbRing::Tx, _) => assert_eq!(ty, 0x0),
        (DbRing::Rx, _) => assert_eq!(ty, 0x2),
        (DbRing::Cq, DbOp::Arm { .. }) => assert_eq!(ty, 0x6),
        (DbRing::Cq, _) => assert_eq!(ty, 0x4),
        (DbRing::Nq, DbOp::Arm { .. }) => assert_eq!(ty, 0xb),
        (DbRing::Nq, _) => assert_eq!(ty, if p7 { 0xe } else { 0xa }),
    }
    // Bits no field owns stay clear.
    assert_eq!(v & (0x7u64 << 27), 0);
    assert_eq!(v & (0xfu64 << 52), 0);
    assert_eq!(v & (1u64 << 57), 0);
    assert_eq!(v & (1u64 << 59), 0);
}

/// The opaque round-trips; the first BD's word decodes to what was asked.
#[kani::proof]
fn tx_bd_fields() {
    let idx: u16 = kani::any();
    let bds: u8 = kani::any();
    assert_eq!(split_tx_opaque(tx_opaque(idx, bds)), (idx, bds));
    let long: bool = kani::any();
    let only: bool = kani::any();
    let n: u8 = kani::any();
    kani::assume(n >= 1 && n <= 31);
    let len: u32 = kani::any();
    kani::assume(len < 0x1_0000);
    match first_flags(long, n, len, only) {
        None => assert!(len >= 9728),
        Some(f) => {
            assert!(len < 9728);
            let b = tx_bd(f, len as u16, 0, 0);
            let w = TxBdWord::decode(u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
            assert_eq!(w.long, long);
            assert_eq!(w.end, only);
            assert!(!w.no_cmpl);
            assert_eq!(w.bds, n);
            assert_eq!(u32::from(w.len), len);
        }
    }
}

/// `bnxt_lhint_arr[]`: four hints, non-decreasing in the length.
#[kani::proof]
fn length_hints() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    kani::assume(a <= b && b < 9728);
    let (ha, hb) = (lhint(a).unwrap(), lhint(b).unwrap());
    assert!(ha <= hb);
    assert_eq!(hb & !(3 << tx::LHINT_SHIFT), 0);
}

/// A response is done only when it is ours, plausibly long and valid;
/// "ours" never depends on the valid byte.
#[kani::proof]
fn response_progress() {
    let hdr = RespHeader {
        error_code: HwrmErr(kani::any()),
        req_type: kani::any(),
        seq_id: kani::any(),
        resp_len: kani::any(),
    };
    let want: u16 = kani::any();
    let valid: u8 = kani::any();
    let area: usize = kani::any();
    kani::assume(area >= 8 && area <= 4096);
    let p = progress(&hdr, want, valid, area);
    let len = hdr.resp_len as usize;
    assert_eq!(
        p == Progress::Done,
        len != 0 && hdr.seq_id == want && len >= 8 && len <= area && valid != 0
    );
    if matches!(p, Progress::OutOfSeq { .. }) {
        assert!(hdr.seq_id != want && len != 0);
    }
    if p == Progress::Empty {
        assert_eq!(len, 0);
    }
}

/// Whatever VER_GET says, the window stays within what the driver writes
/// and a by-reference request within the request area.
#[kani::proof]
fn channel_geometry() {
    let g = Geometry::from_ver(kani::any(), kani::any(), kani::any(), kani::any());
    assert!(g.max_req_len >= 16 && g.max_req_len <= WINDOW);
    assert!(g.max_ext_req_len >= 128 && g.max_ext_req_len <= RESP_OFF);
    let len: usize = kani::any();
    kani::assume(len <= 128);
    // Every request this driver builds (at most 128 bytes) is accepted
    // one way or the other.
    assert!(len <= g.max_req_len || len <= g.max_ext_req_len);
}

/// The HWRM bound never exceeds the firmware's (or Linux's) maximum.
#[kani::proof]
fn command_bounds() {
    let t = Timeouts::LINUX;
    let def: u16 = kani::any();
    let max: u16 = kani::any();
    let b = command_bound(&t, def, max);
    let cap = if max == 0 {
        t.hwrm_max
    } else {
        core::time::Duration::from_secs(u64::from(max))
    };
    assert!(b.limit <= cap);
    assert!(b.limit > core::time::Duration::ZERO);
    let d: u32 = kani::any();
    kani::assume(d <= 1_000_000);
    assert!(!dsecs(d, t.health_poll).is_zero());
}

/// A ring and its page table fit the buffer `mem_bytes` asks for; the
/// table marks exactly the last two pages on P5.
#[kani::proof]
fn ring_layout() {
    let bytes: usize = kani::any();
    kani::assume(bytes >= 16 && bytes <= 16 << 15);
    let n = pages(bytes);
    assert!(n * PAGE >= bytes && (n - 1) * PAGE < bytes);
    let need = mem_bytes(bytes);
    if n > 1 {
        assert!(need >= n * PAGE + 8 * n);
    } else {
        assert_eq!(need, bytes);
    }
    let i: usize = kani::any();
    kani::assume(i < n);
    let addr: u64 = kani::any::<u64>() & !0xfff;
    let e = pte(addr, i, n, true);
    assert_eq!(e & !0xfff, addr);
    assert!(e & PTE_VALID != 0);
    assert_eq!(
        e & PTE_LAST != 0,
        n >= 1 && i + 1 == n && !(n >= 2 && i == n - 2)
    );
    assert_eq!(e & PTE_NEXT_TO_LAST != 0, n >= 2 && i == n - 2);
    assert_eq!(pte(addr, i, n, false), addr);
}

/// Health locations through window 3 stay inside it; the status classes
/// partition every word.
#[kani::proof]
fn health_registers() {
    let l = RegLoc(kani::any());
    let off = l.health_win_off();
    assert!(off >= 0x3000 && off <= 0x3ffc && off % 4 == 0);
    assert_eq!(l.offset() & 3, 0);
    let s: u32 = kani::any();
    let classes = [
        fw_status::is_booting(s),
        fw_status::is_healthy(s),
        fw_status::is_err(s),
    ];
    assert_eq!(classes.iter().filter(|c| **c).count(), 1);
    assert_eq!(
        fw_status::must_abort(s),
        s != 0 && !fw_status::is_healthy(s)
    );
}

/// RESET_NOTIFY is fatal exactly for reason 2 and never waits zero.
#[kani::proof]
fn reset_notify_decode() {
    let c = AsyncCmpl {
        event_id: crate::wire::event::id::RESET_NOTIFY,
        data1: kani::any(),
        data2: kani::any(),
        timestamp_lo: kani::any(),
        timestamp_hi: kani::any(),
    };
    let AsyncEvent::ResetNotify {
        reason,
        fatal,
        min_dsecs,
        max_dsecs,
        ..
    } = AsyncEvent::decode(&c)
    else {
        panic!("RESET_NOTIFY decodes as one")
    };
    assert_eq!(fatal, reason == reset_reason::FW_EXCEPTION_FATAL);
    assert!(min_dsecs > 0 && max_dsecs > 0);
}

/// `bnxt_alloc_ctx_pg_tbls()`'s levels: a shape exactly when there is
/// something to back and a two-level table reaches it; the data pages
/// cover the bytes with less than a page to spare; two levels exactly
/// when more than one table's worth of pages or depth 2 was asked for;
/// every table (top or second level) has at most 512 entries and the
/// second-level tables cover the data pages.
#[kani::proof]
fn ctx_levels() {
    use crate::ctx::{MAX_CTX_PAGES, MAX_CTX_TOTAL_PAGES, Shape};
    let mem: u64 = kani::any();
    let depth: u8 = kani::any();
    kani::assume(mem <= (MAX_CTX_TOTAL_PAGES as u64 + 2) * PAGE as u64);
    kani::assume(depth <= 3);
    let n = mem.div_ceil(PAGE as u64);
    match Shape::of(mem, depth) {
        None => assert!(mem == 0 || n > MAX_CTX_TOTAL_PAGES as u64),
        Some(s) => {
            assert!(mem > 0 && n <= MAX_CTX_TOTAL_PAGES as u64);
            let d = s.data_pages as u64;
            assert!(d * PAGE as u64 >= mem && (d - 1) * (PAGE as u64) < mem);
            assert_eq!(s.depth == 2, d > MAX_CTX_PAGES as u64 || depth > 1);
            assert_eq!(s.depth == 0, d == 1 && depth == 0);
            assert!(s.top_entries() <= MAX_CTX_PAGES);
            if s.depth == 2 {
                let t = s.tables as u64;
                assert!(t * MAX_CTX_PAGES as u64 >= d && (t - 1) * (MAX_CTX_PAGES as u64) < d);
            } else {
                assert_eq!(s.tables, 0);
            }
            let top = u32::from(s.depth >= 1);
            assert_eq!(s.pages(), top + s.tables + s.data_pages);
        }
    }
}

/// `bnxt_setup_ctxm_pg_tbls()`'s count stays in `[min, max]` (the maximum
/// winning, as `clamp_t()`), and away from the bounds it is the smallest
/// multiple at or above the request.
#[kani::proof]
#[kani::stub(u64::div_ceil, div_ceil)]
fn ctx_entries() {
    use crate::ctx::entries_for;
    use crate::wire::bs::CtxCaps;
    let want: u32 = kani::any();
    let mult: u8 = kani::any();
    let min: u32 = kani::any();
    let max: u32 = kani::any();
    kani::assume(mult <= 16);
    let c = CtxCaps {
        entry_multiple: mult,
        min_entries: min,
        max_entries: max,
        ..CtxCaps::default()
    };
    let e = entries_for(&c, want);
    assert!(e <= max);
    if min <= max {
        assert!(e >= min);
    }
    if e != min && e != max {
        assert!(e >= want);
        if mult > 0 {
            assert_eq!(e % u32::from(mult), 0);
            assert!(e - want < u32::from(mult));
        } else {
            assert_eq!(e, want);
        }
    }
}

/// Context page-table entries are valid, keep the page address and never
/// carry a ring's `LAST` bits; the attribute byte is 4 KiB pages and the
/// depth.
#[kani::proof]
fn ctx_entries_and_attrs() {
    use crate::ctx::ctx_pte;
    use crate::wire::bs::pg_attr;
    let addr: u64 = kani::any::<u64>() & !0xfff;
    let e = ctx_pte(addr);
    assert_eq!(e & !0xfff, addr);
    assert!(e & PTE_VALID != 0);
    assert_eq!(e & (PTE_LAST | PTE_NEXT_TO_LAST), 0);
    let d: u8 = kani::any();
    let a = pg_attr(d);
    assert_eq!(a & 0xf0, 0);
    assert_eq!(a, d.min(2));
}

/// The arena layout: every instance of every planned type starts where the
/// previous one ends, so no two tables share a page and all of them fit
/// in the plan's page count.
#[kani::proof]
#[kani::unwind(10)]
fn ctx_arena_is_disjoint() {
    use crate::ctx::{CtxKind, CtxPlan, KINDS, Planned, Shape};
    use crate::wire::bs::CtxCaps;
    let kidx = kani::any::<usize>() % KINDS;
    let mut p = CtxPlan::default();
    let mut total = 0u64;
    for i in 0..KINDS {
        let used: bool = kani::any();
        let depth: u8 = kani::any();
        let data: u32 = kani::any();
        let tables: u32 = kani::any();
        // One instance everywhere but the kind under test, which has up
        // to eight (the fast-path TQM rings).
        let bmap: u32 = if i == kidx {
            u32::from(kani::any::<u8>())
        } else {
            0
        };
        kani::assume(depth <= 2 && data >= 1 && data <= 1 << 18 && tables <= 512);
        let caps = CtxCaps {
            instance_bmap: bmap,
            ..CtxCaps::default()
        };
        p.kinds[i] = Planned {
            used,
            caps,
            entries: 1,
            shape: Shape {
                depth,
                data_pages: data,
                tables,
            },
        };
        total += p.kinds[i].pages();
    }
    p.pages = total;
    let k = CtxKind::ALL[kidx];
    let pl = *p.get(k);
    kani::assume(pl.used);
    let inst: u32 = kani::any();
    kani::assume(inst < pl.caps.instances());
    let start = p.first_page(k, inst);
    let end = start + u64::from(pl.shape.pages());
    assert!(end <= p.pages);
    if inst + 1 < pl.caps.instances() {
        assert_eq!(p.first_page(k, inst + 1), end);
    } else if (k as usize) + 1 < KINDS {
        assert_eq!(p.first_page(CtxKind::ALL[k as usize + 1], 0), end);
    }
}

/// `u64::div_ceil` by its definition: the one multiple of `d` in `n..n + d`,
/// divided. Solvers are slow at finding a quotient and quick at checking one.
fn div_ceil(n: u64, d: u64) -> u64 {
    assert!(d != 0 && n <= u64::MAX - d);
    let q: u64 = kani::any();
    let multiple = q.checked_mul(d);
    kani::assume(multiple.is_some_and(|m| m >= n && m - n < d));
    q
}
