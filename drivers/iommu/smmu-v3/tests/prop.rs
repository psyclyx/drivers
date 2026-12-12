//! Property tests: a domain against a reference page map (and through
//! the model's own table walker), and the command queue under arbitrary
//! batches.

mod common;

use std::collections::BTreeMap;

use common::*;
use hw::DmaBuffer;
use iommu::Prot;
use proptest::prelude::*;
use smmu_v3::{Cmd, Domain, DomainConfig, Invalid};
use smmu_v3_model::{Abort, ModelConfig};

/// The window the operations touch: 16 MiB inside the second GiB.
const BASE: u64 = 0x4000_0000;
const PAGES: u64 = 4096;

#[derive(Debug, Clone)]
enum Op {
    Map { page: u64, n: u64, pa_page: u64 },
    Unmap { page: u64, n: u64 },
}

fn ops() -> impl Strategy<Value = Vec<Op>> {
    let op = prop_oneof![
        (0..PAGES, 1u64..64, 0u64..1024).prop_map(|(page, n, pa_page)| Op::Map {
            page,
            n,
            pa_page
        }),
        (0..PAGES, 1u64..64).prop_map(|(page, n)| Op::Unmap { page, n }),
    ];
    prop::collection::vec(op, 1..40)
}

proptest! {
    #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 2 } else { 48 }, failure_persistence: None, ..ProptestConfig::default() })]

    /// Maps succeed exactly when no page of the range is mapped, unmaps
    /// exactly when every page is; a refused call changes nothing; the
    /// domain's own walk and the model SMMU's walk agree with the
    /// reference after every step; and unmapping everything gives every
    /// table page back.
    #[test]
    fn domain_matches_a_page_map(ops in ops(), probes in prop::collection::vec(0..PAGES, 8)) {
        let mut w = world(ModelConfig::default());
        bring_up(&mut w);
        let (_cdt, mut dom) = attach_s1(&mut w, SID, 9, 15);
        let spare0 = dom.spare_pages();
        // Physical pages: 4 MiB the device may reach, off 2 MiB alignment
        // so every leaf is a 4 KiB page.
        let mem = w.sim.alloc(1024 * 4096 + 4096, 4096);
        let pa0 = mem.bus_addr().0 | 0x1000;
        let mut reference: BTreeMap<u64, u64> = BTreeMap::new();

        for op in &ops {
            match *op {
                Op::Map { page, n, pa_page } => {
                    let n = n.min(PAGES - page);
                    let pa = pa0 + (pa_page.min(1023 - n.min(1023))) * 4096;
                    let busy = (page..page + n).any(|p| reference.contains_key(&p));
                    let r = dom.map(&w.sim, BASE + page * 4096, pa, n * 4096, Prot::READ | Prot::WRITE);
                    if busy {
                        let first = (page..page + n).find(|p| reference.contains_key(p)).unwrap();
                        prop_assert_eq!(r, Err(Invalid::Mapped { iova: BASE + first * 4096 }.into()));
                    } else {
                        prop_assert_eq!(r, Ok(()));
                        for i in 0..n {
                            reference.insert(page + i, pa + i * 4096);
                        }
                    }
                }
                Op::Unmap { page, n } => {
                    let n = n.min(PAGES - page);
                    let all = (page..page + n).all(|p| reference.contains_key(&p));
                    match dom.unmap(BASE + page * 4096, n * 4096) {
                        Ok(f) => {
                            prop_assert!(all, "unmap of a hole succeeded");
                            prop_assert!(f.request.leaf && f.request.uniform);
                            prop_assert_eq!(f.request.leaf_size, 4096);
                            w.sim.run(w.cmdq.invalidate(&w.sim, &f.request)).unwrap();
                            dom.flushed(f);
                            for p in page..page + n {
                                reference.remove(&p);
                            }
                        }
                        Err(e) => {
                            prop_assert!(!all, "unmap of a mapped range failed: {:?}", e);
                            let first = (page..page + n).find(|p| !reference.contains_key(p)).unwrap();
                            prop_assert_eq!(e, Invalid::NotMapped { iova: BASE + first * 4096 }.into());
                        }
                    }
                }
            }
            for &p in &probes {
                let want = reference.get(&p).copied();
                prop_assert_eq!(dom.iova_to_phys(BASE + p * 4096 + 8).map(|(pa, _)| pa), want.map(|pa| pa + 8));
                let seen = w.sim.with_device(|m, cx| m.translate(cx, SID, BASE + p * 4096 + 8, false));
                let expect = want.map(|pa| pa + 8).ok_or(Abort::Event(0x10));
                prop_assert_eq!(seen, expect);
            }
            while w.evtq.pop(&w.sim).unwrap().is_some() {}
        }

        // Unmapping the whole GiB unlinks the level-1 table entry and the
        // subtree under it (an error only if nothing was ever mapped).
        if let Ok(f) = dom.unmap(BASE, 1 << 30) {
            prop_assert!(!f.request.leaf);
            w.sim.run(w.cmdq.invalidate(&w.sim, &f.request)).unwrap();
            dom.flushed(f);
        }
        // The level-1 table stays linked from the root, as in Linux (no
        // page size unmaps a level-0 entry); every other page is back.
        let ever = ops.iter().any(|o| matches!(o, Op::Map { .. }));
        prop_assert_eq!(dom.spare_pages(), spare0 - u32::from(ever), "a table page leaked");
        prop_assert_eq!(dom.stale_pages(), 0);
    }

    /// Any sequence of command batches, with and without syncs, ends with
    /// every command executed in order.
    #[test]
    fn command_batches_execute_in_order(batches in prop::collection::vec((1u32..20, any::<bool>()), 1..30)) {
        let mut w = world(ModelConfig { cmdqs: 5, ..ModelConfig::default() });
        bring_up(&mut w);
        let before = w.sim.with_device(|m, _| m.commands.len());
        let mut expect = Vec::new();
        let mut sid = 0u32;
        for (n, sync) in batches {
            let cmds: Vec<Cmd> = (0..n).map(|i| Cmd::cfgi_ste(sid + i, true)).collect();
            sid += n;
            if sync {
                w.sim.run(w.cmdq.issue(&w.sim, cmds.iter().copied())).unwrap();
            } else {
                loop {
                    match w.cmdq.submit(&w.sim, cmds.iter().copied(), false) {
                        Ok(_) => break,
                        Err(_) => w.sim.tick(),
                    }
                }
            }
            expect.extend(cmds.iter().map(|c| c.0));
            expect.extend(sync.then_some(Cmd::sync(smmu_v3::wire::cmd::SyncCs::Sev, 0).0));
        }
        w.sim.tick();
        let got = w.sim.with_device(|m, _| m.commands[before..].to_vec());
        prop_assert_eq!(got, expect);
    }
}

#[test]
fn a_domain_reports_its_geometry() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let caps = *w.ctrl.caps();
    let cfg = DomainConfig::s1(&caps, 1).unwrap();
    assert_eq!((cfg.ias, cfg.oas, cfg.coherent_walk), (48, 44, true));
    let d = Domain::<_, 4>::new(w.sim.alloc(4096, 4096), cfg).unwrap();
    let cd = d.cd();
    assert_eq!((cd.asid(), cd.ttb0(), cd.t0sz()), (1, d.ttbr(), 16));
    assert!(d.into_buffers()[0].is_some());
}
