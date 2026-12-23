//! `arm::tree` against a page-indexed flat map, read back by a walker that
//! shares no code with it.
use std::collections::BTreeMap;

use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma};
use iommu::PageSizes;
use iommu::arm::tree::{Extent, Flush, Invalid, Layout, Tree};
use proptest::prelude::*;

type Chunk = HostDma<Box<[u8]>>;
const PG: u64 = 4096;
const M2: u64 = 2 << 20;
const RW: u64 = 1 << 10 | 1 << 6;

fn chunk(addr: u64, pages: usize) -> Chunk {
    // Dirty memory: the tree must not rely on zeroed pages.
    HostDma::new(vec![0xff; pages * 4096].into_boxed_slice(), BusAddr(addr))
}
fn layout(leaves: PageSizes) -> Layout {
    Layout {
        ias: 39,
        oas: 40,
        leaves,
        table_attrs: 0,
        asid: 9,
    }
}
fn blocks() -> PageSizes {
    PageSizes::SZ_4K.with(PageSizes::SZ_2M)
}
fn one(pa: u64, len: u64) -> impl Iterator<Item = Extent> + Clone {
    core::iter::once(Extent { pa, len })
}

/// Every translation reachable from the root, by raw descriptor bits, and
/// every table page visited.
fn walk<const C: usize>(chunks: &[Option<Chunk>; C], root: u64) -> (BTreeMap<u64, u64>, Vec<u64>) {
    fn entry<const C: usize>(chunks: &[Option<Chunk>; C], table: u64, i: u64) -> u64 {
        let c = chunks
            .iter()
            .flatten()
            .find(|c| table >= c.bus_addr().0 && table < c.bus_addr().0 + c.len() as u64)
            .expect("the walker left the donated pages");
        c.read_u64_le((table - c.bus_addr().0 + i * 8) as usize)
    }
    let (mut map, mut tables) = (BTreeMap::new(), vec![root]);
    let mut todo = vec![(root, 0u64, 30u32)];
    while let Some((table, base, shift)) = todo.pop() {
        for i in 0..512 {
            let e = entry(chunks, table, i);
            let (va, pa) = (base + (i << shift), e & 0xffff_ffff_f000);
            match (e & 3, shift) {
                (0 | 2, _) => {}
                (3, 12) => drop(map.insert(va, pa | (e & 0xfff & !3))),
                (3, _) => {
                    tables.push(pa);
                    todo.push((pa, va, shift - 9));
                }
                (1, 21 | 30) => {
                    for p in 0..(1u64 << shift) / PG {
                        map.insert(va + p * PG, (pa + p * PG) | (e & 0xfff & !3));
                    }
                }
                _ => panic!("reserved descriptor {e:#x}"),
            }
        }
    }
    (map, tables)
}

#[test]
fn blocks_are_used_only_when_allowed_and_counted_exactly() {
    let h = NopHal::new();
    for (sizes, tables) in [(blocks(), 1), (PageSizes::SZ_4K, 1 + 16)] {
        let mut t = Tree::<_, 1>::new(chunk(0x10_0000, 18), layout(sizes)).unwrap();
        assert_eq!(t.free_pages(), 17);
        assert_eq!(t.tables_needed(M2, one(4 * M2, 16 * M2)), Ok(tables));
        t.map(&h, M2, one(4 * M2, 16 * M2), RW).unwrap();
        assert_eq!(t.free_pages(), 17 - tables);
        let (pa, _, size) = t.translate(M2 + 0x5123).unwrap();
        assert_eq!(pa, 4 * M2 + 0x5123);
        assert_eq!(size, if tables == 1 { M2 } else { PG });
    }
}

#[test]
fn a_cut_block_is_refused_and_widened() {
    let h = NopHal::new();
    let mut t = Tree::<_, 1>::new(chunk(0, 8), layout(blocks())).unwrap();
    t.map(&h, 0, one(0, 2 * M2), RW).unwrap();
    assert_eq!(t.widen(PG, PG), Ok((0, M2)));
    assert_eq!(t.widen(M2 - PG, 2 * PG), Ok((0, 2 * M2)));
    assert_eq!(t.unmap(&h, PG, PG), Err(Invalid::PartialBlock { va: 0 }));
    assert_eq!(
        t.unmap(&h, 0, M2 + PG),
        Err(Invalid::PartialBlock { va: M2 })
    );
    let f = t.unmap(&h, 0, M2).unwrap().unwrap();
    assert!(f.request.leaf && f.request.uniform && f.request.leaf_size == M2);
    assert!(t.translate(0).is_none() && t.translate(M2).is_some());
}

#[test]
fn table_pages_stay_out_of_use_until_flushed() {
    let h = NopHal::new();
    let mut t = Tree::<_, 1>::new(chunk(0, 3), layout(PageSizes::SZ_4K)).unwrap();
    t.map(&h, 0, one(M2, PG), RW).unwrap();
    let f = t.unmap(&h, 0, M2).unwrap().unwrap();
    assert_eq!(
        (f.stale_pages(), t.stale_pages(), t.free_pages()),
        (1, 1, 0)
    );
    assert!(!f.request.leaf);
    assert_eq!(
        t.map(&h, 1 << 30, one(0, PG), RW),
        Err(Invalid::TablePages { short: 2 })
    );
    t.flushed(f);
    assert_eq!((t.stale_pages(), t.free_pages()), (0, 1));
    // Nothing mapped and no tables below: nothing owed.
    assert_eq!(t.unmap(&h, 0, M2), Ok(None));
}

#[test]
fn unsuitable_requests_change_nothing() {
    let h = NopHal::new();
    let mut t = Tree::<_, 2>::new(chunk(0, 4), layout(blocks())).unwrap();
    assert!(t.give(chunk(3 * PG, 1)).is_err(), "overlap");
    assert!(
        t.give(chunk(1 << 40, 1)).is_err(),
        "beyond the output range"
    );
    assert!(t.give(chunk(8 * PG + 8, 2)).is_err(), "unaligned");
    let two = [
        Extent { pa: 0, len: PG },
        Extent {
            pa: 1 << 40,
            len: PG,
        },
    ];
    for r in [
        t.map(&h, 0, two.into_iter(), RW),
        t.map(&h, (1 << 39) - PG, one(0, 2 * PG), RW),
        t.map(&h, 0, one(0, 0), RW),
        t.map(&h, 1, one(0, PG), RW),
        t.map(&h, 0, one(0, PG), 1 << 12),
        t.map(&h, 0, core::iter::empty(), RW),
    ] {
        assert!(r.is_err());
    }
    assert_eq!(t.free_pages(), 3);
    assert!(t.translate(0).is_none());
    // The last page of the space is usable.
    t.map(&h, (1 << 39) - PG, one(0, PG), RW).unwrap();
    assert!(t.translate(!0).is_none());
}

#[derive(Debug, Clone)]
enum Op {
    Map(u64, Vec<(u64, u64)>),
    Unmap(u64, u64),
    Flush(usize),
    Give,
}

/// Addresses near 2 MiB and 1 GiB boundaries, where the cases are.
fn va() -> impl Strategy<Value = u64> {
    (
        0u64..3,
        0u64..4,
        prop_oneof![Just(0u64), Just(511), 0u64..512],
    )
        .prop_map(|(g, m, p)| (g << 30) + m * M2 + p * PG)
}
fn len() -> impl Strategy<Value = u64> {
    prop_oneof![1u64..8, Just(512), Just(1024), 1u64..1100].prop_map(|p| p * PG)
}
fn op() -> impl Strategy<Value = Op> {
    let pa = prop_oneof![
        (0u64..64).prop_map(|m| m * M2),
        (0u64..40_000).prop_map(|p| p * PG)
    ];
    prop_oneof![
        4 => (va(), prop::collection::vec((pa, len()), 1..4)).prop_map(|(v, e)| Op::Map(v, e)),
        4 => (va(), len()).prop_map(|(v, l)| Op::Unmap(v, l)),
        2 => (0usize..8).prop_map(Op::Flush),
        1 => Just(Op::Give),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(192))]
    /// After any sequence the hardware's view equals the flat map; a refusal
    /// changes nothing; the page count promised is the page count used; and
    /// a page handed to an unfinished flush is never linked again.
    #[test]
    fn agrees_with_a_flat_map(ops in prop::collection::vec(op(), 1..24), big in any::<bool>()) {
        let h = NopHal::new();
        let sizes = if big { blocks() } else { PageSizes::SZ_4K };
        let mut t = Tree::<_, 3>::new(chunk(1 << 36, 7), layout(sizes)).unwrap();
        let mut flat = BTreeMap::<u64, u64>::new();
        let mut owed: Vec<Flush> = vec![];
        let (mut total, mut given) = (7u32, 1u64);
        for op in ops {
            match op {
                Op::Map(va, ext) => {
                    let ext: Vec<_> = ext.into_iter().map(|(pa, len)| Extent { pa, len }).collect();
                    let pages: Vec<(u64, u64)> = ext.iter()
                        .flat_map(|e| (0..e.len / PG).map(move |i| e.pa + i * PG))
                        .enumerate().map(|(i, pa)| (va + i as u64 * PG, pa)).collect();
                    let clash = pages.iter().map(|p| p.0).find(|v| flat.contains_key(v));
                    let free = t.free_pages();
                    let need = t.tables_needed(va, ext.iter().copied());
                    match t.map(&h, va, ext.iter().copied(), RW) {
                        Ok(()) => {
                            prop_assert!(clash.is_none());
                            prop_assert_eq!(need, Ok(free - t.free_pages()));
                            flat.extend(pages.into_iter().map(|(v, p)| (v, p | RW)));
                        }
                        Err(Invalid::Mapped { va }) => {
                            prop_assert_eq!(clash, Some(va));
                            prop_assert_eq!(free, t.free_pages());
                        }
                        Err(Invalid::TablePages { short }) => {
                            prop_assert!(clash.is_none());
                            prop_assert_eq!(need, Ok(free + short));
                            prop_assert_eq!(free, t.free_pages());
                        }
                        Err(e) => prop_assert!(false, "{e:?}"),
                    }
                }
                Op::Unmap(va, len) => {
                    let wide = t.widen(va, len).unwrap();
                    prop_assert!(wide.0 <= va && wide.0 + wide.1 >= va + len);
                    let r = t.unmap(&h, va, len);
                    if wide != (va, len) {
                        let refused = matches!(r, Err(Invalid::PartialBlock { .. }));
                        prop_assert!(refused);
                        continue;
                    }
                    let had = flat.range(va..va + len).count();
                    flat.retain(|v, _| !(va..va + len).contains(v));
                    if let Some(f) = r.unwrap() {
                            prop_assert_eq!((f.request.iova, f.request.size), (va, len));
                            owed.push(f);
} else {
prop_assert_eq!(had, 0);
}
                }
                Op::Flush(i) if i < owed.len() => t.flushed(owed.swap_remove(i)),
                Op::Give if given < 3 => {
                    prop_assert!(t.give(chunk(given << 20, 5)).is_ok());
                    given += 1;
                    total += 5;
                }
                Op::Flush(_) | Op::Give => {}
            }
            // Conservation: every page is linked, free or stale.
            let owed_pages: u32 = owed.iter().map(Flush::stale_pages).sum();
            prop_assert_eq!(owed_pages, t.stale_pages());
            prop_assert!(t.free_pages() + t.stale_pages() < total);
        }
        let probe: Vec<_> = flat.iter().take(50).map(|(v, p)| (*v, *p)).collect();
        for (v, p) in probe {
            prop_assert_eq!(t.translate(v + 5).unwrap().0, (p & !0xfff) + 5);
        }
        let (root, free, stale) = (t.root(), t.free_pages(), t.stale_pages());
        let (seen, mut tables) = walk(&t.into_chunks(), root);
        prop_assert_eq!(seen, flat);
        let linked = tables.len() as u32;
        tables.sort_unstable();
        tables.dedup();
        prop_assert_eq!(tables.len() as u32, linked, "a table is linked twice");
        prop_assert_eq!(linked + free + stale, total);
    }
}
