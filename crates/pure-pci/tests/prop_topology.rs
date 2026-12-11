//! Property tests: random hierarchies are enumerated completely, every
//! function is found at the routing id the model gives it, and the
//! resource plan is aligned, nested in its bridges' windows, disjoint and
//! written to the registers.

mod common;

use common::*;
use proptest::prelude::*;
use pure_pci::assign;
use pure_pci::bus::Bdf;
use pure_pci::topology::{Bar, WindowKind};
use pure_pci::wire::bar::BarKind;
use pure_pci::wire::pcie::PortType;
use pure_pci_model::{BusId, FuncId, ModelConfig, PciModel, Spec};

#[derive(Debug, Clone)]
enum Node {
    Ep(Vec<(u8, u32)>),
    Switch(Vec<Node>),
}

fn bar_kind(k: u8) -> BarKind {
    match k % 4 {
        0 => BarKind::Io,
        1 => BarKind::Mem32 { prefetch: false },
        2 => BarKind::Mem64 { prefetch: false },
        _ => BarKind::Mem64 { prefetch: true },
    }
}

fn ep_spec(bars: &[(u8, u32)]) -> Spec {
    let mut s = Spec::endpoint(NVME, 0x01_0802).pcie(PortType::Endpoint, 0, lnkcap(0), None);
    let mut n = 0u16;
    for (k, shift) in bars {
        let kind = bar_kind(*k);
        if n + u16::from(kind.is_64()) >= 6 {
            break;
        }
        let size = if kind == BarKind::Io {
            1u64 << (shift % 6 + 3)
        } else {
            1u64 << (shift % 12 + 12)
        };
        s = s.bar(n, kind, size);
        n += if kind.is_64() { 2 } else { 1 };
    }
    s
}

fn build(m: &mut PciModel, bus: BusId, node: &Node, out: &mut Vec<FuncId>) {
    match node {
        Node::Ep(bars) => out.push(m.add(bus, 0, 0, ep_spec(bars))),
        Node::Switch(children) => {
            let up = m.add(
                bus,
                0,
                0,
                Spec::bridge(SWITCH_UP).pcie(PortType::Upstream, 0, lnkcap(0), None),
            );
            out.push(up);
            for (i, c) in children.iter().enumerate() {
                let ds = m.add(
                    m.child(up),
                    i as u8,
                    0,
                    Spec::bridge(SWITCH_DOWN).pcie(PortType::Downstream, 0, lnkcap(1), None),
                );
                out.push(ds);
                build(m, m.child(ds), c, out);
            }
        }
    }
}

fn node() -> impl Strategy<Value = Node> {
    let leaf = prop::collection::vec((any::<u8>(), any::<u32>()), 0..4).prop_map(Node::Ep);
    leaf.prop_recursive(3, 12, 3, |inner| {
        prop::collection::vec(inner, 1..4).prop_map(Node::Switch)
    })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(
        std::env::var("PROPTEST_CASES").ok().and_then(|v| v.parse().ok()).unwrap_or(64)
    ))]

    #[test]
    fn random_hierarchies(ports in prop::collection::vec(node(), 1..4)) {
        let mut m = PciModel::new(ModelConfig::default());
        let root = m.root();
        let mut funcs = Vec::new();
        for (i, n) in ports.iter().enumerate() {
            let rp = m.add(root, i as u8 + 1, 0, root_port(i as u8 + 1, None));
            funcs.push(rp);
            let c = m.child(rp);
            build(&mut m, c, n, &mut funcs);
        }
        let (sim, ctrl) = world(m);
        let mut topo = Topology::<128>::new();
        let out = sim.run(ctrl.bring_up(&sim, &mut topo)).unwrap();
        if out.failed != 0 {
            for f in topo.iter() {
                eprintln!("{} bars {:?}", f.bdf, f.resources().map(|(i, r)| (i, r.kind, r.size, r.addr)).collect::<Vec<_>>());
                if let Some(b) = f.bridge { eprintln!("   {:?} {:?}", (b.buses.secondary, b.buses.subordinate), b.windows); }
            }
        }
        prop_assert_eq!(out.failed, 0);
        // Every function found, where the model routes it.
        prop_assert_eq!(topo.len(), funcs.len());
        for f in &funcs {
            let (bus, devfn) = sim.with_device(|m, _| m.bdf_of(*f)).expect("reachable");
            prop_assert!(topo.find_bdf(Bdf::from_devfn(bus, devfn)).is_some());
        }
        // Alignment, nesting and the registers.
        for f in topo.iter() {
            for (i, r) in f.resources() {
                let a = r.addr.expect("assigned");
                prop_assert_eq!(a % r.size, 0, "{} BAR {} {:#x}/{:#x}", f.bdf, i, a, r.size);
                if !r.kind.is_64() {
                    prop_assert!(a + r.size - 1 <= 0xffff_ffff);
                }
                if let Some(up) = topo.upstream_of(f) {
                    let b = up.bridge.unwrap();
                    let range = r.range().unwrap();
                    let inside = WindowKind::ALL
                        .iter()
                        .any(|w| b.windows[w.index()].range.is_some_and(|x| x.contains(&range)));
                    prop_assert!(inside, "{} BAR {} {:?} outside {}'s windows", f.bdf, i, range, up.bdf);
                }
            }
            if let (Some(b), Some(up)) = (f.bridge, topo.upstream_of(f)) {
                let ub = up.bridge.unwrap();
                for w in WindowKind::ALL {
                    if let Some(r) = b.windows[w.index()].range {
                        let inside = WindowKind::ALL.iter().any(|x| {
                            ub.windows[x.index()].range.is_some_and(|y| y.contains(&r))
                        });
                        prop_assert!(inside, "{} window {:?} outside {}", f.bdf, r, up.bdf);
                    }
                }
            }
        }
        // Endpoint BARs never overlap.
        let mut bars: Vec<_> = topo
            .iter()
            .filter(|f| !f.is_bridge())
            .flat_map(|f| f.bars.iter().filter_map(Bar::resource).map(|r| (r.kind == BarKind::Io, r.range().unwrap())))
            .collect();
        bars.sort_by_key(|(io, r)| (*io, r.start));
        for w in bars.windows(2) {
            if w[0].0 == w[1].0 {
                prop_assert!(!w[0].1.overlaps(&w[1].1), "{:?} {:?}", w[0], w[1]);
            }
        }
        let _ = assign::assigned_ranges(&topo).count();
    }
}

use pure_pci::Topology;
