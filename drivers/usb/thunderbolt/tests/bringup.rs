//! Bring-up against the model: the NHI, the control channel, the host
//! router, and a dock found by its plug event after the host reset, with
//! its USB3 tunnel; the PCIe tunnel on approval.

mod common;

use common::*;
use thunderbolt::topology::PortRef;
use thunderbolt::tunnel::Kind;
use thunderbolt::wire::Route;
use thunderbolt::wire::config::{AdapterType, Hop};
use thunderbolt_model::{ModelConfig, pci_config};

#[test]
fn dock_is_enumerated_and_tunnelled() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let mut w = world(cfg);
    let c = bring_up(&mut w, &pci);
    assert_eq!(c.added, 1, "{c:?}");
    let stats = w.sim.with_device(|m, _| m.stats());
    assert!(stats.port_resets >= 2, "{stats:?}");
    assert!(stats.plug_acks >= 1, "{stats:?}");

    let dock_route = Route::ROOT.downstream(1).unwrap();
    let dock = w.dom.find(dock_route).expect("dock enumerated");
    let r = w.dom.topology().get(dock).unwrap();
    assert!(r.is_usb4() && r.link_usb4);
    assert_eq!(r.upstream(), 1);
    assert!(r.credits.allocation);
    assert_eq!(r.port(5).unwrap().kind, AdapterType::PcieUp);
    // The dock is configured: enabled, CV, PTO and UTO.
    let cs5 = w
        .sim
        .with_device(|m, _| m.router_dword(dock_route, 5))
        .unwrap();
    assert_ne!(cs5 & (1 << 31), 0, "CV");
    assert_ne!(cs5 & (1 << 24), 0, "PTO");
    assert_ne!(cs5 & (1 << 25), 0, "UTO");

    // A USB3 tunnel came up with the dock.
    let usb3: Vec<_> = w.dom.tunnels().filter(|t| t.kind == Kind::Usb3).collect();
    assert_eq!(usb3.len(), 1);
    assert_eq!(usb3[0].src, PortRef::new(w.dom.root().unwrap(), 8));
    assert_eq!(usb3[0].dst, PortRef::new(dock, 7));
    let (up, down) = usb3[0].allocated.unwrap();
    assert_eq!((up, down), (18_000, 18_000));

    // PCIe on approval.
    let c = w
        .sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .expect("authorize");
    assert_eq!(c.tunnels_up, 1);
    // Host PCIe down (6) hop 8 -> lane 1 HopID 9 (USB3 took 8 there first),
    // and the dock's lane 1 hop 9 -> PCIe up (5) HopID 8.
    let h: Hop = w.sim.with_device(|m, _| m.hop(Route::ROOT, 6, 8)).unwrap();
    assert!(h.enable);
    assert_eq!((h.out_port, h.next_hop, h.priority, h.weight), (1, 9, 3, 1));
    let h = w.sim.with_device(|m, _| m.hop(dock_route, 1, 9)).unwrap();
    assert!(h.enable);
    assert_eq!((h.out_port, h.next_hop, h.initial_credits), (5, 8, 32));
    // Both PCIe adapters enabled.
    let pe = |route, port| {
        w.sim
            .with_device(|m, _| m.port_dword(route, port, 0x10))
            .unwrap()
            >> 31
    };
    assert_eq!((pe(Route::ROOT, 6), pe(dock_route, 5)), (1, 1));
}
