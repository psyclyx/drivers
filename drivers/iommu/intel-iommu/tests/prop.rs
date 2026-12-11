//! Property tests: the domain's page table against a map of pages, the
//! codecs against brute force, the DMAR parser against arbitrary bytes.

use std::collections::BTreeMap;

use hw::dma::HostDma;
use hw::{BusAddr, NopHal};
use intel_iommu::ctrl::Unit;
use intel_iommu::regs::{Cap, Ecap, Ver};
use intel_iommu::wire::fault::FaultRecord;
use intel_iommu::wire::inv::{IotlbInv, MAX_AGAW_PFN_WIDTH, psi_aligned, range_last};
use intel_iommu::wire::pte::{chunk_level, level_size};
use intel_iommu::wire::{Caps, Flush};
use intel_iommu::{Domain, Error, Invalid, Perms, Quirks};
use proptest::prelude::*;

const POOL: BusAddr = BusAddr(0x4000_0000);

fn unit(large: u64, cm: bool) -> Unit {
    let cap = Cap(0)
        .with(Cap::ND, 6)
        .with(Cap::SAGAW, 0b0110)
        .with(Cap::MGAW, 47)
        .with(Cap::SLLPS, large)
        .with(Cap::PSI, 1)
        .with(Cap::MAMV, 18)
        .with(Cap::CM, cm.into());
    Unit::new(Caps::new(Ver(0x10), cap, Ecap(0)), Quirks::NONE)
}

fn pool(pages: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0xa5; pages * 4096], POOL)
}

/// IOVAs that put mappings in different tables at every level.
fn iova_page() -> impl Strategy<Value = u64> {
    prop_oneof![
        0u64..64,
        (0u64..8).prop_map(|p| (511 << 18) + p),
        (0u64..8).prop_map(|p| (1 << 27) + (3 << 18) + p),
    ]
}

#[derive(Debug, Clone)]
enum Op {
    Map {
        iova: u64,
        pa: u64,
        pages: u64,
        write: bool,
    },
    Unmap {
        iova: u64,
        pages: u64,
    },
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        (iova_page(), 0u64..1 << 20, 1u64..6, any::<bool>()).prop_map(
            |(iova, pa, pages, write)| Op::Map {
                iova,
                pa,
                pages,
                write
            }
        ),
        (iova_page(), 1u64..6).prop_map(|(iova, pages)| Op::Unmap { iova, pages }),
    ]
}

/// Does `f`'s IOTLB invalidation cover `first..first + pages` (pages)?
fn covers(f: &Flush, did: u16, first: u64, pages: u64) -> bool {
    match f.iotlb {
        Some(IotlbInv::Global) => true,
        Some(IotlbInv::Domain { did: d }) => d == did,
        Some(IotlbInv::Pages {
            did: d, addr, am, ..
        }) => {
            d == did && addr <= first << 12 && range_last(addr, am) >= ((first + pages) << 12) - 1
        }
        None => false,
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    /// With 4 KiB pages only, map and unmap behave exactly like a map of
    /// pages: all-or-nothing, overlap refused, unmapping a hole refused,
    /// every translation agreeing, every unmap's flush covering its range.
    #[test]
    fn domain_matches_a_page_map(ops in proptest::collection::vec(op(), 1..40), cm in any::<bool>()) {
        let unit = unit(0, cm);
        let hal = NopHal::new();
        let mut dom = Domain::new(pool(64), 2, &unit).unwrap();
        let mut model: BTreeMap<u64, (u64, bool)> = BTreeMap::new();
        for op in ops {
            match op {
                Op::Map { iova, pa, pages, write } => {
                    let perms = if write { Perms::RW } else { Perms::READ };
                    let clash = (iova..iova + pages).any(|p| model.contains_key(&p));
                    let r = dom.map(&hal, iova << 12, pa << 12, pages << 12, perms);
                    match r {
                        Ok(f) => {
                            prop_assert!(!clash);
                            prop_assert_eq!(f.iotlb.is_some(), cm);
                            if cm { prop_assert!(covers(&f, 2, iova, pages)); }
                            for i in 0..pages { model.insert(iova + i, (pa + i, write)); }
                        }
                        Err(Error::Invalid(Invalid::AlreadyMapped { iova: at })) => {
                            prop_assert!(clash);
                            prop_assert!(model.contains_key(&(at >> 12)));
                        }
                        Err(e) => prop_assert!(false, "map failed: {e}"),
                    }
                }
                Op::Unmap { iova, pages } => {
                    let all = (iova..iova + pages).all(|p| model.contains_key(&p));
                    match dom.unmap(iova << 12, pages << 12) {
                        Ok(f) => {
                            prop_assert!(all);
                            prop_assert!(covers(&f, 2, iova, pages));
                            for i in 0..pages { model.remove(&(iova + i)); }
                        }
                        Err(Error::Invalid(Invalid::NotMapped { iova: at })) => {
                            prop_assert!(!all);
                            prop_assert!(!model.contains_key(&(at >> 12)));
                        }
                        Err(e) => prop_assert!(false, "unmap failed: {e}"),
                    }
                }
            }
            for base in [0u64, 511 << 18, (1 << 27) + (3 << 18)] {
                for p in base..base + 70 {
                    let got = dom.translate((p << 12) + 0x123).unwrap();
                    match model.get(&p) {
                        None => prop_assert!(got.is_none(), "page {p:#x} should be unmapped"),
                        Some(&(pa, write)) => {
                            let t = got.unwrap();
                            prop_assert_eq!(t.pa, (pa << 12) + 0x123);
                            prop_assert_eq!(t.perms.contains(Perms::WRITE), write);
                            prop_assert_eq!(t.page_size, 4096);
                        }
                    }
                }
            }
        }
    }

    /// With large pages, every mapped byte translates to its physical
    /// address, and larger pages are used only where both sides align.
    #[test]
    fn large_page_maps_translate(maps in proptest::collection::vec((0u64..8, 0u64..8, 1u64..1100), 1..6)) {
        let unit = unit(0b11, false);
        let hal = NopHal::new();
        let mut dom = Domain::new(pool(64), 5, &unit).unwrap();
        let mut done: Vec<(u64, u64, u64)> = Vec::new();
        for (slot, pa_slot, pages) in maps {
            let iova = slot << 30;
            let pa = (pa_slot << 30) + if pa_slot % 2 == 0 { 0 } else { 0x1000 };
            let len = pages << 12;
            let clash = done.iter().any(|&(i, _, l)| iova < i + l && i < iova + len);
            match dom.map(&hal, iova, pa, len, Perms::RW) {
                Ok(_) => { prop_assert!(!clash); done.push((iova, pa, len)); }
                Err(e) => prop_assert!(clash, "{e}"),
            }
        }
        for &(iova, pa, len) in &done {
            for off in [0, 0x1000, (len / 2) & !0xfff, len - 0x1000].into_iter().filter(|o| *o < len) {
                let t = dom.translate(iova + off + 7).unwrap().unwrap();
                prop_assert_eq!(t.pa, pa + off + 7);
                if pa.wrapping_sub(iova) % (2 << 20) != 0 { prop_assert_eq!(t.page_size, 4096); }
            }
        }
    }

    /// `psi_aligned` is the smallest aligned power-of-two cover.
    #[test]
    fn psi_matches_brute_force(start in any::<u64>(), span in any::<u64>()) {
        let last = start.saturating_add(span >> (span % 64));
        let (addr, am) = psi_aligned(start, last);
        let page = start & !0xfff;
        let mut best = None;
        for k in 0..MAX_AGAW_PFN_WIDTH {
            let a = page & !((1u64 << (12 + k)) - 1);
            if range_last(a, k) >= last { best = Some((a, k)); break; }
        }
        let want = best.unwrap_or((0, MAX_AGAW_PFN_WIDTH));
        prop_assert_eq!((addr, am), want);
    }

    /// `chunk_level` picks the largest allowed page that fits and aligns.
    #[test]
    fn chunk_level_matches_brute_force(iova in any::<u64>(), pa in any::<u64>(), len in 1u64..1 << 32, large in 0u8..4, top in 3u8..6) {
        let (iova, pa, len) = (iova & !0xfff, pa & !0xfff, (len + 0xfff) & !0xfff);
        let got = chunk_level(iova, pa, len, large, top);
        let want = (1..=3u8).rev().find(|&l| {
            let s = level_size(l);
            (l == 1 || (large & (1 << (l - 2)) != 0 && l < top)) && iova % s == 0 && pa % s == 0 && len >= s
        });
        prop_assert_eq!(Some(got), want);
    }

    /// Merged invalidations cover both inputs.
    #[test]
    fn merged_flushes_cover_both(a in 0u64..1 << 30, an in 1u64..64, b in 0u64..1 << 30, bn in 1u64..64, same in any::<bool>()) {
        let unit = unit(0, true);
        let (da, db) = (3, if same { 3 } else { 4 });
        let fa = Flush::unmapped(&unit.caps, da, a << 12, ((a + an) << 12) - 1);
        let fb = Flush::unmapped(&unit.caps, db, b << 12, ((b + bn) << 12) - 1);
        let m = fa.merge(fb, &unit.caps);
        prop_assert!(covers(&m, da, a, an));
        prop_assert!(covers(&m, db, b, bn) || matches!(m.iotlb, Some(IotlbInv::Global)));
    }

    /// Fault records decode what they encode, and any four dwords decode
    /// without panicking.
    #[test]
    fn fault_records_roundtrip(dw in any::<[u32; 4]>()) {
        if let Some(r) = FaultRecord::decode(dw) {
            prop_assert_eq!(FaultRecord::decode(r.encode()), Some(r));
            let _ = r.to_string();
        } else {
            prop_assert_eq!(dw[3] >> 31, 0);
        }
    }

    /// Arbitrary bytes after a valid header never panic the parser, and
    /// every walk ends within the table's length.
    #[test]
    fn dmar_parser_is_total(body in proptest::collection::vec(any::<u8>(), 0..200)) {
        let mut t = intel_iommu::wire::dmar::example().to_vec();
        t.truncate(48);
        t.extend_from_slice(&body);
        let len = t.len() as u32;
        t[4..8].copy_from_slice(&len.to_le_bytes());
        t[9] = 0;
        let sum = t.iter().fold(0u8, |s, b| s.wrapping_add(*b));
        t[9] = 0u8.wrapping_sub(sum);
        let d = intel_iommu::wire::dmar::Dmar::parse(&t).unwrap();
        let mut n = 0;
        for s in d.structures() {
            n += 1;
            prop_assert!(n <= t.len());
            if let Ok(intel_iommu::wire::dmar::Structure::Drhd(u)) = s {
                for sc in u.scopes.iter().flatten() {
                    let _ = sc.resolve(|_, _, f| Some(f));
                }
            }
        }
        let _ = intel_iommu::wire::dmar::Dmar::parse(&body);
    }
}
