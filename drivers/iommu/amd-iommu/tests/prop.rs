//! Property tests of the pure codecs against direct models, the IVRS
//! parser against arbitrary bytes, and a domain against both a map model
//! and the simulated IOMMU's own walker.

mod common;

use std::collections::BTreeMap;

use amd_iommu::wire::cmd::{aligned_piece, decode_inv_address, inv_address};
use amd_iommu::wire::event::{Event, EventKind};
use amd_iommu::wire::ivrs::{Block, Blocks, Entries, Ivrs, example};
use amd_iommu::wire::pte::{Perms, Pte, SZ_512G, leaf_entries, leaf_level, level_shift};
use amd_iommu::wire::{Dte, Flush};
use amd_iommu_model::ModelConfig;
use common::*;
use proptest::prelude::*;

/// The smallest naturally aligned power-of-two block (at least a page)
/// holding both addresses, by search.
fn cover_model(a: u64, l: u64) -> Option<(u64, u64)> {
    (12..52).map(|lg2| 1u64 << lg2).find_map(|s| {
        let base = a & !(s - 1);
        (l - base < s).then_some((base, s))
    })
}

proptest! {
    #[test]
    fn inv_address_is_the_smallest_cover(a: u64, span in 0u64..1 << 40) {
        let l = a.saturating_add(span);
        let got = decode_inv_address(inv_address(a, l));
        match cover_model(a, l) {
            Some((base, size)) if size < 1 << 51 => prop_assert_eq!(got, Some((base, size))),
            _ => {
                if let Some((base, size)) = got {
                    prop_assert!(base <= a & !0xfff && l - base < size);
                }
            }
        }
    }

    #[test]
    fn np_cache_pieces_tile_the_range(a in 0u64..1 << 40, span in 0u64..1 << 32) {
        let l = a + span;
        let mut at = a;
        let mut n = 0;
        while at <= l {
            let e = aligned_piece(at, l);
            let size = e - at + 1;
            prop_assert!(size.is_power_of_two() && e <= l);
            prop_assert!(at == 0 || at.is_multiple_of(size));
            n += 1;
            if e == l { break; }
            at = e + 1;
        }
        prop_assert!(n <= 2 * 64);
    }

    #[test]
    fn leaves_roundtrip(lg2 in 12u32..52, pa: u64, r: bool, w: bool) {
        prop_assume!(1u64 << lg2 != SZ_512G);
        let pa = (pa & ((1 << 52) - 1)) & !((1u64 << lg2) - 1);
        let level = leaf_level(lg2);
        let perms = Perms { read: r, write: w };
        let e = Pte::leaf(pa, lg2, level, perms);
        prop_assert!(e.is_leaf(level));
        prop_assert_eq!(e.page_lg2(level), lg2);
        prop_assert_eq!(e.page_addr(level), pa);
        prop_assert_eq!(e.perms(), perms);
        prop_assert!(level_shift(level) <= lg2 && lg2 < level_shift(level) + 9);
        prop_assert_eq!(leaf_entries(lg2) << level_shift(level), 1usize << lg2);
    }

    #[test]
    fn events_roundtrip(t in 1u8..16, devid: u16, pasid in 0u32..1 << 20, flags in 0u16..1 << 12, address: u64) {
        let kind = EventKind::from_raw(t);
        let e = Event::decode(Event::encode(kind, devid, pasid, flags, address)).unwrap();
        prop_assert_eq!((e.kind, e.devid, e.pasid, e.flags, e.address), (kind, devid, pasid, flags, address));
    }

    #[test]
    fn dtes_roundtrip(domid: u16, mode in 0u8..7, root: u64) {
        let root = root & 0x000f_ffff_ffff_f000;
        let d = Dte::translated(domid, mode, root);
        prop_assert_eq!((d.domain_id(), d.mode(), d.root()), (domid, mode, root));
        prop_assert!(d.is_valid() && d.translation_valid() && d.read() && d.write());
        prop_assert_eq!(Dte::from_bytes(&d.to_bytes()), d);
        prop_assert!(d.upper_first(Dte::NONE) && !Dte::NONE.upper_first(d));
    }

    #[test]
    fn ivrs_never_panics_on_bytes(bytes in proptest::collection::vec(any::<u8>(), 0..300)) {
        let _ = Ivrs::parse(&bytes);
        for b in Blocks::from_offset(&bytes, 0).take(1000) {
            if let Ok(Block::Ivhd(h)) = b {
                let _ = h.last_devid();
                for c in h.ranges(0xffff).take(1000) { let _ = c; }
            }
        }
        prop_assert!(Entries::from_bytes(&bytes).count() <= bytes.len());
    }

    #[test]
    fn ivrs_never_panics_on_mutations(edits in proptest::collection::vec((0usize..152, any::<u8>()), 1..8)) {
        let mut t = example();
        for (at, v) in edits { t[at] = v; }
        // Fix the checksum so the walk runs.
        t[9] = 0;
        let s = t.iter().fold(0u8, |s, b| s.wrapping_add(*b));
        t[9] = 0u8.wrapping_sub(s);
        if let Ok(ivrs) = Ivrs::parse(&t) {
            let _ = ivrs.target_ivhd_type();
            let _ = ivrs.last_devid(0);
            for u in ivrs.units() {
                for c in u.ranges(0xffff) { let _ = c; }
            }
            for m in ivrs.memory_definitions() { let _ = m.unity_map(0xffff); }
        }
    }
}

#[derive(Debug, Clone)]
enum Op {
    Map { page: u64, pages: u64, delta: u64 },
    Unmap { page: u64, pages: u64 },
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        (
            0u64..4096,
            1u64..1100,
            prop_oneof![Just(0u64), Just(512), Just(16), 0u64..1 << 20]
        )
            .prop_map(|(page, pages, delta)| Op::Map { page, pages, delta }),
        (0u64..4096, 1u64..600).prop_map(|(page, pages)| Op::Unmap { page, pages }),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    /// Maps and unmaps against a page map; every page the model holds
    /// translates the same through the software walk and through the
    /// simulated IOMMU's walker; a refused call changes nothing.
    #[test]
    fn domain_matches_model_and_iommu(ops in proptest::collection::vec(op(), 1..12)) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        let mut rig = bring_up(&sim, &mut ctrl);
        let mut dom = domain(&sim, &ctrl, DOMID, 64);
        attach(&sim, &mut rig, NVME, &dom);
        let mut model: BTreeMap<u64, u64> = BTreeMap::new();
        for o in ops {
            match o {
                Op::Map { page, pages, delta } => {
                    let pa_page = page + 0x10_0000 + delta;
                    let free = (page..page + pages).all(|p| !model.contains_key(&p));
                    let r = dom.map(&sim, page << 12, pa_page << 12, pages << 12, amd_iommu::Perms::RW);
                    if free {
                        // The pool is large enough for any of these.
                        prop_assert!(r.is_ok(), "{:?}", r);
                        for i in 0..pages { model.insert(page + i, pa_page + i); }
                    } else {
                        prop_assert!(r.is_err());
                    }
                }
                Op::Unmap { page, pages } => {
                    if let Ok(f) = dom.unmap(page << 12, pages << 12) {
                        for i in 0..pages { prop_assert!(model.remove(&(page + i)).is_some()); }
                        apply(&sim, &mut rig, f);
                    }
                }
            }
        }
        apply(&sim, &mut rig, Flush::domain(DOMID));
        for p in 0..5200u64 {
            let t = dom.translate(p << 12).unwrap().map(|t| t.pa >> 12);
            prop_assert_eq!(t, model.get(&p).copied(), "page {:#x}", p);
        }
        for (&p, &pa) in model.iter().step_by(37) {
            let got = sim.with_device(|m, cx| m.translate(cx, NVME, (p << 12) | 0x123, true));
            prop_assert_eq!(got.ok(), Some((pa << 12) | 0x123));
        }
    }
}
