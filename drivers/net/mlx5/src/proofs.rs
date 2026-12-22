//! Kani harnesses for the pure functions: the PRM codec, the command
//! message layout, ownership bits, work-queue index arithmetic, the
//! doorbell words, timeouts, the page-request bookkeeping, the health
//! miss counter, the LSO WQE layout, flow-match fields, RQT entries, DTOR
//! timeouts and MTU conversions.

use crate::ctrl::{Timeouts, apply_dtor};
use crate::health::{MAX_MISSES, miss_step};
use crate::pages::{MAX_RECLAIM_NPAGES, PageWork, chunk};
use crate::regs::{be_pair, iseg_timeout_ms, split_be_pair};
use crate::wire::cmd::{BLOCK_DATA, INLINE, Loc, blocks_for, locate, signature};
use crate::wire::cqe::cqe_is_sw;
use crate::wire::eqe::{eqe_is_sw, eqe_owner_for};
use crate::wire::prm::{Fld, Fld64, Prm, xor8};
use crate::wire::reg::{Dtor, PortStatus, hw_to_sw_mtu, sw_to_hw_mtu};
use crate::wire::steering::{Match, rqt_entry};
use crate::wire::wqe::{
    CtrlSeg, DataSeg, EthSeg, HEADER_DS, INL_HDR_START_SZ, MAX_DATA_SEGS, MAX_INLINE_HEADER,
    MAX_WQEBBS, SEND_WQE_DS, lso_ds, wqebbs_for,
};
use crate::wq;

/// MLX5_SET then MLX5_GET returns the value's low `width` bits, and
/// every bit outside the field is untouched.
#[kani::proof]
fn fld_set_get_roundtrip() {
    let raw: [u8; 8] = kani::any();
    let dw: u32 = kani::any();
    let pos: u32 = kani::any();
    let width: u32 = kani::any();
    kani::assume(dw < 2 && pos < 32 && width >= 1 && width <= 32 && pos + width <= 32);
    let v: u32 = kani::any();
    let f = Fld {
        off: dw * 32 + pos,
        width,
    };
    let mut b = raw;
    f.set(&mut b, v);
    let mask = if width == 32 {
        u32::MAX
    } else {
        (1u32 << width) - 1
    };
    assert!(f.get(&b) == v & mask);
    // the other dword is untouched
    let other = (1 - dw) as usize;
    assert!(b.dword(other) == raw.dword(other));
    // bits of this dword outside the field are untouched
    let shift = 32 - pos - width;
    let fmask = mask << shift;
    assert!(b.dword(dw as usize) & !fmask == raw.dword(dw as usize) & !fmask);
}

/// A 64-bit field is the two dwords, high first.
#[kani::proof]
fn fld64_roundtrip() {
    let v: u64 = kani::any();
    let mut b = [0u8; 16];
    Fld64 { off: 64 }.set(&mut b, v);
    assert!(Fld64 { off: 64 }.get(&b) == v);
    assert!(b.dword(2) == (v >> 32) as u32 && b.dword(3) == v as u32);
}

/// Every message byte has one home, inside a block's data, in a block
/// the message has.
#[kani::proof]
fn message_layout_is_injective_and_in_bounds() {
    let a: usize = kani::any();
    let b: usize = kani::any();
    kani::assume(a < 1 << 16 && b < 1 << 16 && a != b);
    assert!(locate(a) != locate(b));
    match locate(a) {
        Loc::Inline(o) => assert!(o == a && a < INLINE),
        Loc::Block { index, within } => {
            assert!(within < BLOCK_DATA);
            assert!(index < blocks_for(a + 1));
            assert!(INLINE + index * BLOCK_DATA + within == a);
        }
    }
}

/// `blocks_for` is the fewest blocks that hold a message.
#[kani::proof]
fn blocks_for_is_minimal() {
    let len: usize = kani::any();
    kani::assume(len < 1 << 20);
    let n = blocks_for(len);
    assert!(INLINE + n * BLOCK_DATA >= len);
    if n > 0 {
        assert!(INLINE + (n - 1) * BLOCK_DATA < len);
    }
}

/// The entry signature makes the whole entry xor to 0xff
/// (`verify_signature()`).
#[kani::proof]
#[kani::unwind(65)]
fn entry_signature_completes_the_xor() {
    let mut e: [u8; 64] = kani::any();
    e[0x3d] = 0;
    e[0x3d] = signature(&e);
    assert!(xor8(&e) == 0xff);
}

/// An EQE the device wrote on pass `pi >> log` is the software's for a
/// consumer at `pi`, and not for one a pass behind; the initial owner is
/// never valid on the first pass.
#[kani::proof]
fn eq_ownership() {
    let pi: u32 = kani::any();
    let log: u32 = kani::any();
    kani::assume(log <= 24);
    assert!(eqe_is_sw(eqe_owner_for(pi, log), pi, log));
    let size = 1u32 << log;
    if pi >= size {
        assert!(!eqe_is_sw(eqe_owner_for(pi - size, log), pi, log));
    }
    if pi < size {
        assert!(!eqe_is_sw(crate::wire::eqe::OWNER_INIT, pi, log));
    }
}

/// The same for CQEs (`mlx5_cqwq_get_cqe()`), with `op_own = 0xf1`
/// invalid on the first pass.
#[kani::proof]
fn cq_ownership() {
    let cc: u32 = kani::any();
    let log: u32 = kani::any();
    let opcode: u8 = kani::any();
    kani::assume(log <= 24 && opcode < 16);
    let owner = ((cc >> log) & 1) as u8;
    assert!(cqe_is_sw((opcode << 4) | owner, cc, log));
    assert!(!cqe_is_sw((opcode << 4) | (owner ^ 1), cc, log));
    if cc < 1 << log {
        assert!(!cqe_is_sw(crate::wire::cqe::OP_OWN_INIT, cc, log));
    }
}

/// NOP padding: a WQE of up to 16 blocks placed after the padding never
/// crosses the end of the ring, and the padding is shorter than the WQE.
#[kani::proof]
fn send_wqes_never_wrap() {
    let log: u32 = kani::any();
    let pc: u16 = kani::any();
    let wqebbs: u32 = kani::any();
    kani::assume(log >= 1 && log <= 15 && wqebbs >= 1 && wqebbs <= MAX_WQEBBS);
    let size = 1u32 << log;
    kani::assume(wqebbs <= size);
    let pad = wq::nops_before(size, pc, wqebbs);
    let at = pc.wrapping_add(pad as u16);
    assert!(wq::slot(at, size) + wqebbs <= size);
    assert!(pad < wqebbs);
    assert!(pad == 0 || wq::slot(at, size) == 0);
}

/// The in-flight window: a counter is outstanding exactly when it lies
/// within `[cc, pc)`; free slots never exceed the ring.
#[kani::proof]
fn outstanding_window() {
    let pc: u16 = kani::any();
    let n: u16 = kani::any();
    let k: u16 = kani::any();
    let log: u32 = kani::any();
    kani::assume(log >= 1 && log <= 15);
    let size = 1u32 << log;
    kani::assume(u32::from(n) <= size);
    let cc = pc.wrapping_sub(n);
    assert!(wq::in_flight(pc, cc) == u32::from(n));
    assert!(wq::outstanding(pc, cc, cc.wrapping_add(k)) == (k < n));
    assert!(wq::free(size, pc, cc) == size - u32::from(n));
}

/// A send's size in blocks: 1..=16 for 1..=62 buffers.
#[kani::proof]
fn send_sizes() {
    let segs: u32 = kani::any();
    kani::assume(segs >= 1 && segs <= MAX_DATA_SEGS);
    let b = wqebbs_for(HEADER_DS + segs);
    assert!(b >= 1 && b <= MAX_WQEBBS);
    assert!(b * 4 >= HEADER_DS + segs && (b - 1) * 4 < HEADER_DS + segs);
}

/// The CQ arm word carries `sn` in 29..28, the command bit and the
/// counter's low 24 bits, and nothing else.
#[kani::proof]
fn arm_word_fields() {
    let sn: u32 = kani::any();
    let cc: u32 = kani::any();
    let sol: bool = kani::any();
    let w = wq::arm_word(sn, sol, cc);
    assert!((w >> 28) & 3 == sn & 3);
    assert!(w >> 30 == 0);
    assert!((w >> 24) & 0xf == u32::from(sol));
    assert!(w & 0xff_ffff == cc & 0xff_ffff);
    let eqn: u8 = kani::any();
    let d = wq::eq_doorbell_word(eqn, cc);
    assert!(d >> 24 == u32::from(eqn) && d & 0xff_ffff == cc & 0xff_ffff);
}

/// `mlx5_write64()`'s byte order: the first word's big-endian bytes,
/// then the second's.
#[kani::proof]
fn be_pair_byte_order() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    let v = be_pair(a, b);
    let bytes = v.to_le_bytes();
    let ab = a.to_be_bytes();
    let bb = b.to_be_bytes();
    assert!(bytes[0] == ab[0] && bytes[3] == ab[3] && bytes[4] == bb[0] && bytes[7] == bb[3]);
    assert!(split_be_pair(v) == (a, b));
}

/// The control and data segments round-trip.
#[kani::proof]
fn wqe_segments_roundtrip() {
    let c = CtrlSeg {
        opcode: kani::any(),
        wqe_index: kani::any(),
        sqn: kani::any::<u32>() & 0xff_ffff,
        ds: kani::any::<u8>() & 0x3f,
        fm_ce_se: kani::any(),
    };
    assert!(CtrlSeg::decode(&c.encode()) == c);
    let d = DataSeg {
        byte_count: kani::any(),
        lkey: kani::any(),
        addr: kani::any(),
    };
    assert!(DataSeg::decode(&d.encode()) == d);
}

/// Init-segment timeouts: the value scaled by its unit (ms, s, min, h;
/// the third unit bit ignored), without overflow. Each unit is taken by
/// itself, so that the solver multiplies by a constant.
#[kani::proof]
fn iseg_timeouts() {
    for (code, unit) in [(0, 1), (1, 1000), (2, 60_000), (3, 3_600_000)] {
        let w = kani::any::<u32>() & !(3 << 29) | code << 29;
        let ms = iseg_timeout_ms(w);
        assert!(ms == u64::from(w & 0xf_ffff) * unit);
        assert!(ms <= 0xf_ffff * 3_600_000);
    }
}

/// A page request never asks back more than 50000 pages at once, and
/// give and take never both remain.
#[kani::proof]
fn page_requests() {
    let mut w = PageWork::default();
    let a: i32 = kani::any();
    let b: i32 = kani::any();
    w.request(0, a, false, false);
    assert!(i64::from(w.take) <= -i64::from(MAX_RECLAIM_NPAGES));
    w.request(0, b, false, false);
    assert!(w.give == 0 || w.take == 0);
    let net = i64::from(a.max(MAX_RECLAIM_NPAGES)) + i64::from(b.max(MAX_RECLAIM_NPAGES));
    assert!(i64::from(w.give) - i64::from(w.take) == net);
    let rem: u32 = kani::any();
    let cap: u32 = kani::any();
    let c = chunk(rem, cap);
    assert!(c <= rem && c <= cap && (c == rem || c == cap));
}

/// The miss counter reports exactly on the third unchanged poll and
/// resets on any change.
#[kani::proof]
fn health_miss_counter() {
    let m: u8 = kani::any();
    let prev: u32 = kani::any();
    let count: u32 = kani::any();
    let (m2, report) = miss_step(m, prev, count);
    if count == prev {
        assert!(m2 == m.saturating_add(1));
        assert!(report == (m2 == MAX_MISSES));
    } else {
        assert!(m2 == 0 && !report);
    }
}

/// An LSO send's layout: the inlined header (from byte 14 of the Ethernet
/// segment) ends before the first data segment, the WQE stays within 16
/// blocks, and only headers of 2..=MAX_INLINE_HEADER bytes with at least
/// one buffer are laid out. The Ethernet segment round-trips its inline
/// fields.
#[kani::proof]
fn lso_layout() {
    let ihs: u32 = kani::any();
    let segs: u32 = kani::any();
    kani::assume(segs <= 64);
    match lso_ds(ihs, segs) {
        Some((inl, ds)) => {
            assert!((INL_HDR_START_SZ..=MAX_INLINE_HEADER).contains(&ihs) && segs >= 1);
            // eseg at 16, inline from 16 + 14; data at 32 + 16 * inl
            assert!(16 + 14 + ihs <= 32 + SEND_WQE_DS as u32 * inl);
            assert!(SEND_WQE_DS as u32 * inl < ihs + SEND_WQE_DS as u32);
            assert!(ds == HEADER_DS + inl + segs);
            assert!(wqebbs_for(ds) <= MAX_WQEBBS);
        }
        None => assert!(
            ihs < INL_HDR_START_SZ
                || ihs > MAX_INLINE_HEADER
                || segs == 0
                || HEADER_DS + (ihs - INL_HDR_START_SZ).div_ceil(16) + segs > MAX_WQEBBS * 4
        ),
    }
    let e = EthSeg {
        cs_flags: kani::any(),
        mss: kani::any(),
        inline_sz: kani::any(),
        inline_start: kani::any(),
    };
    assert!(EthSeg::decode(&e.encode()) == e);
}

/// The match fields a flow group or entry carries round-trip through an
/// `fte_match_param`, and touch nothing past its outer headers.
#[kani::proof]
fn flow_match_roundtrip() {
    let m = Match {
        dmac: kani::any(),
        ethertype: kani::any(),
        ip_protocol: kani::any(),
    };
    let mut b = [0u8; 80];
    m.write(&mut b[..], 0);
    assert!(Match::read(&b[..], 0) == m);
    assert!(b[64..].iter().all(|x| *x == 0));
}

/// Every RQT entry names one of the queues given, and every queue is
/// named when the table has room for all.
#[kani::proof]
#[kani::unwind(9)]
fn rqt_entries_in_range() {
    let rqns: [u32; 8] = kani::any();
    let n: usize = kani::any();
    let i: u32 = kani::any();
    kani::assume(n >= 1 && n <= 8);
    let e = rqt_entry(&rqns[..n], i);
    assert!(rqns[..n].contains(&e));
    let k: usize = kani::any();
    kani::assume(k < n);
    assert!(rqt_entry(&rqns[..n], k as u32) == rqns[k]);
}

/// DTOR replaces only the limits the firmware sets, never a poll
/// interval, and the firmware reset's limit is its own plus the PCIe
/// toggle. Milliseconds are bounded to 16 bits to keep the `Duration`
/// arithmetic tractable; `iseg_timeouts` bounds real values by
/// 0xf_ffff h, so their sum cannot overflow `u64` either.
#[kani::proof]
fn dtor_application() {
    let ms = || u64::from(kani::any::<u16>());
    let d = Dtor {
        pcie_toggle_ms: ms(),
        health_poll_ms: ms(),
        fw_reset_ms: ms(),
        tear_down_ms: 0,
        reclaim_pages_ms: ms(),
    };
    let l = Timeouts::LINUX;
    let t = apply_dtor(l, &d);
    assert!(t.pci_toggle.poll == l.pci_toggle.poll && t.fw_reset.poll == l.fw_reset.poll);
    assert!(t.reclaim.poll == l.reclaim.poll && t.cmd == l.cmd && t.fw_init == l.fw_init);
    let millis = |b: hw::Bound| b.limit.as_secs() * 1000 + u64::from(b.limit.subsec_millis());
    if d.pcie_toggle_ms != 0 {
        assert!(millis(t.pci_toggle) == d.pcie_toggle_ms);
    } else {
        assert!(t.pci_toggle == l.pci_toggle);
    }
    if d.fw_reset_ms != 0 {
        assert!(millis(t.fw_reset) == d.fw_reset_ms + d.pcie_toggle_ms);
    } else {
        assert!(t.fw_reset == l.fw_reset);
    }
}

/// The netdev and hardware MTUs convert both ways, and the port status
/// codes round-trip.
#[kani::proof]
fn mtu_and_port_status() {
    let sw: u16 = kani::any();
    kani::assume(sw <= u16::MAX - 22);
    assert!(sw_to_hw_mtu(sw) == sw + 22 && hw_to_sw_mtu(sw_to_hw_mtu(sw)) == sw);
    let v: u32 = kani::any();
    kani::assume(v < 256);
    assert!(PortStatus::from_raw(v).raw() == v);
}
