//! Random plug, unplug and approval sequences: after each step settles,
//! the connection manager's routers are exactly what is plugged in, every
//! router has its USB3 tunnel, every approved one its PCIe tunnel, and no
//! HopID is held by a tunnel that is gone.

mod common;

use common::*;
use proptest::prelude::*;
use thunderbolt::tunnel::Kind;
use thunderbolt::wire::Route;
use thunderbolt_model::{DeviceSpec, ModelConfig, pci_config};

#[derive(Debug, Clone, Copy)]
enum Op {
    Plug(u8),
    Unplug(u8),
    PlugChained,
    UnplugChained,
    Authorize(u8),
}

fn op() -> impl Strategy<Value = Op> {
    prop_oneof![
        prop_oneof![Just(1u8), Just(3u8)].prop_map(Op::Plug),
        prop_oneof![Just(1u8), Just(3u8)].prop_map(Op::Unplug),
        Just(Op::PlugChained),
        Just(Op::UnplugChained),
        (0u8..3).prop_map(Op::Authorize),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    #[test]
    fn topology_follows_the_plugs(ops in proptest::collection::vec(op(), 1..10)) {
        let cfg = ModelConfig { devices: vec![], ..ModelConfig::default() };
        let pci = pci_config(&cfg);
        let mut w = world(cfg);
        bring_up(&mut w, &pci);
        let r1 = Route::ROOT.downstream(1).unwrap();
        let r3 = Route::ROOT.downstream(3).unwrap();
        let chained = r1.downstream(3).unwrap();
        // (route, plugged, approved)
        let mut state = [(r1, false, false), (r3, false, false), (chained, false, false)];
        for op in ops {
            let now = w.sim.now();
            match op {
                Op::Plug(p) => {
                    let i = usize::from(p == 3);
                    if w.sim.with_device(|m, _| m.plug(Route::ROOT, p, &DeviceSpec::dock(), now)) {
                        state[i].1 = true;
                    }
                }
                Op::Unplug(p) => {
                    let i = usize::from(p == 3);
                    if w.sim.with_device(|m, _| m.unplug(Route::ROOT, p)) {
                        state[i] = (state[i].0, false, false);
                        if p == 1 {
                            state[2] = (chained, false, false);
                        }
                    }
                }
                Op::PlugChained => {
                    if state[0].1 && w.sim.with_device(|m, _| m.plug(r1, 3, &DeviceSpec::dock(), now)) {
                        state[2].1 = true;
                    }
                }
                Op::UnplugChained => {
                    if w.sim.with_device(|m, _| m.unplug(r1, 3)) {
                        state[2] = (chained, false, false);
                    }
                }
                Op::Authorize(i) => {
                    let i = usize::from(i);
                    // Approving the chained dock needs its parent approved:
                    // its PCIe tunnel extends the parent's.
                    let parent_ok = i != 2 || state[0].2;
                    if let Some(id) = w.dom.find(state[i].0) && parent_ok {
                        w.sim.run(w.dom.authorize(&w.sim, &mut w.ctl, id)).unwrap();
                        state[i].2 = true;
                    }
                }
            }
            settle(&mut w);
            for (route, plugged, approved) in state {
                let found = w.dom.find(route);
                prop_assert_eq!(found.is_some(), plugged, "{}", route);
                if let Some(id) = found {
                    let usb3 = w.dom.tunnels().filter(|t| t.kind == Kind::Usb3 && t.dst.router == id).count();
                    let pcie = w.dom.tunnels().filter(|t| t.kind == Kind::Pcie && t.dst.router == id).count();
                    prop_assert_eq!(usb3, 1, "{}", route);
                    prop_assert_eq!(pcie, usize::from(approved), "{}", route);
                }
            }
            // HopIDs held on the host's lane adapters match the tunnels through them.
            let root = w.dom.root().unwrap();
            for lane in [1u8, 3] {
                let p = w.dom.topology().port(thunderbolt::topology::PortRef::new(root, lane)).unwrap();
                let held = (8..=15).filter(|h| p.hopid_used(false, *h)).count();
                let through = w
                    .dom
                    .tunnels()
                    .flat_map(|t| t.paths.iter())
                    .flat_map(|path| path.hops().iter())
                    .filter(|h| h.out_port == thunderbolt::topology::PortRef::new(root, lane))
                    .count();
                prop_assert_eq!(held, through);
            }
        }
    }
}
