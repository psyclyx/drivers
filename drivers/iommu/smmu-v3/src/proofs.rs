//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-smmu-v3`. Each harness states a property over
//! every input of the given width (queue geometries are bounded to small
//! shifts, which the index arithmetic does not depend on).

use iommu::Prot;

use crate::caps::{Caps, Features, IdRegs};
use crate::queue::fit_shift;
use crate::quirks::{Firmware, Options, Revs};
use crate::wire::cd::{Cd, MAIR, Tcr, ips_for_oas};
use crate::wire::cmd::{CMDQ_OP_TLBI_NH_VA, CMDQ_TLBI_1_VA_MASK, CMDQ_TLBI_RANGE_NUM_MAX, Cmd, Va};
use crate::wire::entry::plan;
use crate::wire::event::{Event, EventId, encode};
use crate::wire::pte::{
    ARM_LPAE_MAX_LEVELS, ARM_LPAE_PTE_ADDR_MASK, ARM_LPAE_PTE_AP_RDONLY, ARM_LPAE_PTE_AP_UNPRIV,
    ARM_LPAE_PTE_VALID, Geometry, MAX_ADDR_BITS, MIN_IAS, Pte, lvl_shift, pgsize, prot_to_pte,
};
use crate::wire::queue::{Q_OVERFLOW_FLAG, Queue};
use crate::wire::ste::{
    CdTablePtr, S1Dss, Ste, StreamOpts, l1_desc, l1_desc_decode, l1_idx, l2_idx,
};
use crate::wire::tlbi::{calc_range, range_va, ttl_for};

/// For every queue of 1..16 entries and every reachable producer/consumer
/// pair: `len + space == entries`, full and empty are its ends, `inc`
/// keeps the overflow flag and stays a position, and `consumed` holds
/// exactly for entries the consumer has passed.
#[kani::proof]
fn queue_positions() {
    let shift: u8 = kani::any();
    kani::assume(shift <= 4);
    let q = Queue::new(shift).unwrap();
    let cons: u32 = kani::any();
    let cons = q.pos(cons) | (cons & Q_OVERFLOW_FLAG);
    let len: u32 = kani::any();
    kani::assume(len <= q.entries());
    let prod = q.inc(cons, len);
    assert_eq!(Queue::ovf(prod), Queue::ovf(cons));
    assert!(q.is_position(prod));
    assert_eq!(q.len(prod, cons), len);
    assert_eq!(q.space(prod, cons) + len, q.entries());
    assert_eq!(q.is_empty(prod, cons), len == 0);
    assert_eq!(q.is_full(prod, cons), len == q.entries());
    // The entry at `cons` is consumed once the consumer moves past it.
    assert_eq!(q.consumed(prod, cons), len >= 1);
    assert!(q.offset(prod, 4) < (q.entries() as usize) << 4);
}

/// A queue buffer of any length fits a power-of-two queue no larger than
/// the buffer or the hardware's maximum.
#[kani::proof]
fn queue_fits_its_buffer() {
    let len: usize = kani::any();
    let ent: u8 = kani::any();
    let hw: u8 = kani::any();
    kani::assume(ent <= 6 && hw <= 31);
    match fit_shift(len, ent, hw) {
        None => assert!(len >> ent == 0),
        Some(s) => {
            assert!(s <= hw);
            assert!((1usize << s) <= len >> ent);
        }
    }
}

/// The range invalidations Linux computes cover exactly the requested
/// granules: two representable commands, the first anchored at the start,
/// the second ending at the last granule, together contiguous.
#[kani::proof]
fn tlbi_ranges_cover_exactly() {
    let first: u64 = kani::any();
    let n: u64 = kani::any();
    kani::assume(first < 1 << 40 && n >= 1 && n <= 1 << 36);
    let last = first + n - 1;
    let (a, b) = calc_range(first, last).unwrap();
    assert_eq!(a.start_tg, first);
    assert!(a.num >= 1 && a.num <= (CMDQ_TLBI_RANGE_NUM_MAX + 1));
    assert!(a.scale <= 31);
    let end_a = a.start_tg + a.span();
    assert!(end_a <= last + 1);
    if b.num == 0 {
        assert_eq!(end_a, last + 1);
    } else {
        assert!(b.num <= (CMDQ_TLBI_RANGE_NUM_MAX + 1));
        assert!(b.start_tg >= first && b.start_tg <= end_a);
        assert_eq!(b.start_tg + b.span(), last + 1);
    }
}

/// A range command keeps its `TTL` hint only where the address is
/// aligned to that level's block, never sets `TG` with `NUM = SCALE =
/// TTL = 0` (reserved), and encodes its fields losslessly.
#[kani::proof]
fn tlbi_range_commands_are_legal() {
    let start_tg: u64 = kani::any();
    let num: u64 = kani::any();
    let scale: u32 = kani::any();
    let ttl: u8 = kani::any();
    let leaf: bool = kani::any();
    kani::assume(start_tg < 1 << 52 && num >= 1 && num <= 32 && scale <= 31 && ttl <= 3);
    let r = crate::wire::tlbi::RangeInv {
        start_tg,
        num,
        scale,
    };
    let va = range_va(&r, leaf, ttl);
    if va.ttl != 0 {
        let lg = 12 + 9 * (3 - u32::from(va.ttl));
        assert_eq!(va.addr & ((1 << lg) - 1), 0);
    }
    assert!(!(va.tg != 0 && va.num == 0 && va.scale == 0 && va.ttl == 0));
    let c = Cmd::tlbi_va(CMDQ_OP_TLBI_NH_VA, 1, 0, va);
    assert_eq!(
        c.va(),
        Va {
            addr: va.addr & CMDQ_TLBI_1_VA_MASK,
            ..va
        }
    );
    let leaf_size: u64 = kani::any();
    let t = ttl_for(leaf_size);
    assert!(t <= 3);
    if leaf_size == 1 << 12 {
        assert_eq!(t, 3);
    }
}

/// For every input address size the table geometry has a root of at most
/// one page, and the per-level indices of any IOVA are in range and
/// reassemble it.
#[kani::proof]
#[kani::unwind(5)]
fn page_table_indices() {
    let ias: u8 = kani::any();
    kani::assume(ias >= MIN_IAS && ias <= MAX_ADDR_BITS);
    let g = Geometry::new(ias).unwrap();
    assert!(g.pgd_bits() >= 1 && g.pgd_bits() <= 9);
    assert!(g.start_level() < ARM_LPAE_MAX_LEVELS);
    let iova: u64 = kani::any();
    kani::assume(iova >> ias == 0 && iova & 0xfff == 0);
    let mut back = 0u64;
    let mut l = g.start_level();
    while l < ARM_LPAE_MAX_LEVELS {
        let idx = g.lvl_idx(iova, l);
        assert!(idx < 512);
        if l == g.start_level() {
            assert!(idx < 1 << g.pgd_bits());
        }
        assert!(g.max_entries(iova, l) >= 1);
        back |= (idx as u64) << lvl_shift(l);
        l += 1;
    }
    assert_eq!(back, iova);
}

/// Leaf and table descriptors decode to what was encoded at every level,
/// and the permission bits follow the requested `Prot`.
#[kani::proof]
fn page_table_entries() {
    let pa: u64 = kani::any();
    let perms: u32 = kani::any();
    let level: u8 = kani::any();
    kani::assume(level < ARM_LPAE_MAX_LEVELS);
    let p = Prot(perms & 0x3f);
    let prot = prot_to_pte(p);
    let leaf = Pte::leaf(pa, prot, level);
    assert!(leaf.is_leaf(level) && !leaf.is_table(level));
    assert_eq!(leaf.addr(), pa & ARM_LPAE_PTE_ADDR_MASK);
    assert_eq!(leaf.0 & ARM_LPAE_PTE_VALID, ARM_LPAE_PTE_VALID);
    assert_eq!(
        leaf.0 & ARM_LPAE_PTE_AP_RDONLY != 0,
        p.contains(Prot::READ) && !p.contains(Prot::WRITE)
    );
    assert_eq!(
        leaf.0 & ARM_LPAE_PTE_AP_UNPRIV != 0,
        !p.contains(Prot::PRIV)
    );
    if level < ARM_LPAE_MAX_LEVELS - 1 {
        let t = Pte::table(pa);
        assert!(t.is_table(level) && !t.is_leaf(level));
        assert_eq!(t.addr(), pa & ARM_LPAE_PTE_ADDR_MASK);
    }
}

/// The page size picked for a chunk divides both addresses and fits the
/// remaining length (`iommu_pgsize()`).
#[kani::proof]
#[kani::unwind(5)]
fn page_sizes_fit() {
    let iova: u64 = kani::any();
    let pa: u64 = kani::any();
    let len: u64 = kani::any();
    kani::assume(iova & 0xfff == 0 && pa & 0xfff == 0 && len & 0xfff == 0 && len > 0);
    for min in 0..ARM_LPAE_MAX_LEVELS {
        let (sz, level) = pgsize(iova, pa, len, min);
        assert!(matches!(
            (sz, level),
            (0x1000, 3) | (0x20_0000, 2) | (0x4000_0000, 1)
        ));
        assert!(level >= min);
        assert_eq!((iova | pa) & (sz - 1), 0);
        assert!(sz <= len);
    }
}

/// Every STE the make functions build sets only bits its `used` mask
/// names, keeps its context pointer, and the level-1 descriptor and SID
/// split round-trip.
#[kani::proof]
fn stream_table_entries() {
    let addr: u64 = kani::any();
    let cdmax: u8 = kani::any();
    let dss: u8 = kani::any();
    kani::assume(cdmax < 32 && dss < 3);
    let dss = [S1Dss::Terminate, S1Dss::Bypass, S1Dss::Ssid0][dss as usize];
    let o = StreamOpts {
        attr_types_ovr: kani::any(),
        s1stalld: kani::any(),
        instcfg_data: kani::any(),
        e2h: kani::any(),
    };
    let s = Ste::cdtable(
        CdTablePtr {
            addr,
            s1fmt: 0,
            s1cdmax: cdmax,
        },
        dss,
        kani::any(),
        &o,
    );
    let u = s.used();
    for i in 0..8 {
        assert_eq!(s.0[i] & !u[i], 0);
    }
    assert_eq!(s.s1_context_ptr(), addr & 0x000f_ffff_ffff_ffc0);
    assert_eq!(s.s1cdmax(), cdmax);
    let b = Ste::bypass(&o);
    assert_eq!(b.0[1] & !b.used()[1], 0);
    let l2: u64 = kani::any();
    assert_eq!(l1_desc_decode(l1_desc(l2)), (9, l2 & 0x000f_ffff_ffff_ffc0));
    let sid: u32 = kani::any();
    assert_eq!(l1_idx(sid) * 256 + l2_idx(sid), sid);
}

/// An update plan between any two of the make functions' STEs ends at
/// the target in at most three steps, and a disruptive one clears `V`
/// first.
#[kani::proof]
// 65: comparing two 64-byte entries is a byte loop.
#[kani::unwind(65)]
fn stream_entry_updates_end_at_the_target() {
    let o = StreamOpts::default();
    let pick = |k: u8, addr: u64| match k {
        0 => Ste::INVALID,
        1 => Ste::abort(),
        2 => Ste::bypass(&o),
        _ => Ste::cdtable(
            CdTablePtr {
                addr,
                s1fmt: 0,
                s1cdmax: 0,
            },
            S1Dss::Ssid0,
            false,
            &o,
        ),
    };
    let (a, b): (u8, u8) = (kani::any(), kani::any());
    kani::assume(a < 4 && b < 4);
    let cur = pick(a, kani::any());
    let target = pick(b, kani::any());
    let p = plan(
        &cur.0,
        &target.0,
        &cur.used(),
        &target.used(),
        &Ste::update_safe(&cur, &target),
    );
    let steps = p.steps();
    assert!(steps.len() <= 3);
    if cur == target {
        assert!(steps.is_empty());
    } else {
        assert_eq!(steps[steps.len() - 1], target.0);
    }
    if p.is_disruptive() {
        assert_eq!(steps[0][0] & 1, 0);
    }
}

/// Context descriptors keep their ASID, `TTB0` and `T0SZ`; `IPS` exists
/// exactly for the architected output sizes.
#[kani::proof]
fn context_descriptors() {
    let asid: u16 = kani::any();
    let ttb: u64 = kani::any();
    let ias: u8 = kani::any();
    let oas: u8 = kani::any();
    kani::assume(ias >= MIN_IAS && ias <= MAX_ADDR_BITS);
    assert_eq!(
        ips_for_oas(oas).is_some(),
        matches!(oas, 32 | 36 | 40 | 42 | 44 | 48 | 52)
    );
    if let Some(tcr) = Tcr::s1_4k(ias, oas, kani::any()) {
        let cd = Cd::s1(asid, tcr, ttb, MAIR, false);
        assert!(cd.is_valid());
        assert_eq!(cd.asid(), asid);
        assert_eq!(cd.ttb0(), ttb & 0x000f_ffff_ffff_fff0);
        assert_eq!(cd.t0sz(), 64 - ias);
    }
}

/// Event records decode what was encoded, for every code and field.
#[kani::proof]
fn event_records_round_trip() {
    let code: u8 = kani::any();
    let id = EventId::from_code(code);
    assert_eq!(id.code(), code);
    let ssid: Option<u32> = if kani::any() {
        Some(kani::any::<u32>() & 0xf_ffff)
    } else {
        None
    };
    let class: u8 = kani::any();
    kani::assume(class < 4);
    let ipa: u64 = kani::any::<u64>() & 0x000f_ffff_ffff_f000;
    let e = Event {
        id,
        sid: kani::any(),
        ssid,
        privileged: kani::any(),
        instruction: kani::any(),
        s2: kani::any(),
        read: kani::any(),
        stall: kani::any(),
        stag: kani::any(),
        class,
        ttrnw: kani::any(),
        class_tt: matches!(id, EventId::Permission) && class == 1,
        iova: kani::any(),
        ipa,
        fetch_addr: ipa,
    };
    assert_eq!(Event::decode(&encode(&e)), e);
}

/// Decoding any ID register values never panics, and what decodes keeps
/// Linux's invariants: some translation stage, little-endian tables, a
/// two-level table only past one level-2 table's worth of SIDs, an
/// architected output size.
#[kani::proof]
#[kani::unwind(10)]
fn id_registers_decode() {
    let id = IdRegs {
        idr0: kani::any(),
        idr1: kani::any(),
        idr3: kani::any(),
        idr5: kani::any(),
        iidr: kani::any(),
    };
    if let Ok(c) = Caps::decode(id, &Firmware::default(), Options::NONE) {
        assert!(
            c.features
                .intersects(Features::TRANS_S1.with(Features::TRANS_S2))
        );
        assert!(c.features.contains(Features::TT_LE));
        assert!(!c.features.contains(Features::TWO_LVL_STRTAB) || c.sid_bits > 8);
        assert!(matches!(c.oas, 32 | 36 | 40 | 42 | 44 | 48 | 52));
        assert!(c.s1_oas() <= 48);
        assert!(c.asid_bits == 8 || c.asid_bits == 16);
    }
    let v: u32 = kani::any();
    let r: u32 = kani::any();
    assert!(Revs::All.matches(v, r));
    assert_eq!(Revs::BeforeR1P1.matches(v, r), v < 1 || (v == 1 && r < 1));
}
