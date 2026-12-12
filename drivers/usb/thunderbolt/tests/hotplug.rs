//! Plug, unplug, daisy chains, approval, notifications, the boot paths
//! (host router reset by the NHI; no reset and a scan) and the rescan
//! after lost events.

mod common;

use common::*;
use hw::time::ms;
use thunderbolt::ctl::Event;
use thunderbolt::topology::PortRef;
use thunderbolt::tunnel::Kind;
use thunderbolt::wire::Route;
use thunderbolt::wire::ctl::CfgError;
use thunderbolt_model::{DeviceSpec, ModelConfig, pci_config};

fn dock_route() -> Route {
    Route::ROOT.downstream(1).unwrap()
}

fn up(cfg: ModelConfig) -> World {
    let pci = pci_config(&cfg);
    let mut w = world(cfg);
    bring_up(&mut w, &pci);
    w
}

#[test]
fn unplug_tears_down_and_replug_comes_back() {
    let mut w = up(ModelConfig::default());
    let dock = w.dom.find(dock_route()).unwrap();
    w.sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap();
    assert_eq!(w.dom.tunnels().count(), 2);

    assert!(w.sim.with_device(|m, _| m.unplug(Route::ROOT, 1)));
    let c = settle(&mut w);
    assert_eq!((c.removed, c.tunnels_down), (1, 2));
    assert_eq!(w.dom.find(dock_route()), None);
    assert_eq!(w.dom.tunnels().count(), 0);
    assert_eq!(w.dom.topology().len(), 1);
    // The host's PCIe and USB3 adapters are disabled again and their
    // paths cleared; the HopIDs are free.
    let pe = w
        .sim
        .with_device(|m, _| m.port_dword(Route::ROOT, 6, 0x10))
        .unwrap();
    assert_eq!(pe >> 31, 0);
    let hop = w.sim.with_device(|m, _| m.hop(Route::ROOT, 6, 8)).unwrap();
    assert!(!hop.enable);
    let lane = w
        .dom
        .topology()
        .port(PortRef::new(w.dom.root().unwrap(), 1))
        .unwrap();
    assert!(!lane.hopid_used(false, 8) && lane.remote.is_none());

    let now = w.sim.now();
    assert!(
        w.sim
            .with_device(|m, _| m.plug(Route::ROOT, 1, &DeviceSpec::dock(), now))
    );
    let c = settle(&mut w);
    assert_eq!((c.added, c.tunnels_up), (1, 1), "{c:?}");
    let dock = w.dom.find(dock_route()).unwrap();
    assert!(!w.dom.topology().get(dock).unwrap().authorized);
    w.sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap();
    assert_eq!(w.dom.tunnels().count(), 2);
}

#[test]
fn daisy_chain_enumerates_both_and_tunnels_each_link() {
    let cfg = ModelConfig {
        devices: vec![(1, DeviceSpec::dock().chain(DeviceSpec::dock()))],
        ..ModelConfig::default()
    };
    let mut w = up(cfg);
    let first = w.dom.find(dock_route()).expect("first dock");
    let second_route = dock_route().downstream(3).unwrap();
    let second = w.dom.find(second_route).expect("second dock");
    assert_eq!(w.dom.topology().get(second).unwrap().parent, Some(first));
    // USB3: host -> first, first -> second.
    let usb3: Vec<_> = w.dom.tunnels().filter(|t| t.kind == Kind::Usb3).collect();
    assert_eq!(usb3.len(), 2);
    assert!(
        usb3.iter()
            .any(|t| t.src == PortRef::new(first, 8) && t.dst == PortRef::new(second, 7))
    );
    // Only the tunnel from the host allocates isochronous bandwidth.
    assert_eq!(usb3.iter().filter(|t| t.allocated.is_some()).count(), 1);
    // PCIe needs the first approved before the second has a parent
    // tunnel to extend; each link gets its own tunnel.
    for id in [first, second] {
        w.sim.run(w.dom.authorize(&w.sim, &mut w.ctl, id)).unwrap();
    }
    let pcie: Vec<_> = w.dom.tunnels().filter(|t| t.kind == Kind::Pcie).collect();
    assert_eq!(pcie.len(), 2);
    assert!(
        pcie.iter()
            .any(|t| t.src == PortRef::new(first, 6) && t.dst == PortRef::new(second, 5))
    );

    // Pulling the first takes both, and all four tunnels.
    w.sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    let c = settle(&mut w);
    assert_eq!((c.removed, c.tunnels_down), (2, 4), "{c:?}");
    assert_eq!(w.dom.topology().len(), 1);
}

#[test]
fn second_usb4_port_maps_to_the_second_protocol_adapters() {
    let cfg = ModelConfig {
        devices: vec![(1, DeviceSpec::dock()), (3, DeviceSpec::dock())],
        ..ModelConfig::default()
    };
    let mut w = up(cfg);
    let root = w.dom.root().unwrap();
    let b = w.dom.find(Route::ROOT.downstream(3).unwrap()).unwrap();
    w.sim.run(w.dom.authorize(&w.sim, &mut w.ctl, b)).unwrap();
    // USB4 port 2 (lanes 3/4) maps to the second PCIe down (7) and USB3 down (9).
    let t: Vec<_> = w.dom.tunnels().filter(|t| t.dst.router == b).collect();
    assert!(
        t.iter()
            .any(|t| t.kind == Kind::Pcie && t.src == PortRef::new(root, 7))
    );
    assert!(
        t.iter()
            .any(|t| t.kind == Kind::Usb3 && t.src == PortRef::new(root, 9))
    );
}

#[test]
fn deauthorize_removes_only_pcie() {
    let mut w = up(ModelConfig::default());
    let dock = w.dom.find(dock_route()).unwrap();
    w.sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap();
    let c = w
        .sim
        .run(w.dom.deauthorize(&w.sim, &mut w.ctl, dock))
        .unwrap();
    assert_eq!(c.tunnels_down, 1);
    assert!(w.dom.tunnels().all(|t| t.kind == Kind::Usb3));
    assert!(!w.dom.topology().get(dock).unwrap().authorized);
    // Approving again works (the HopIDs were released).
    w.sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, dock))
        .unwrap();
    assert_eq!(w.dom.tunnels().count(), 2);
}

#[test]
fn notifications_are_acked_and_reported() {
    let mut w = up(ModelConfig::default());
    w.sim
        .with_device(|m, _| m.notify(Route::ROOT, 1, CfgError::PcieWake));
    w.sim
        .with_device(|m, _| m.notify(Route::ROOT, 1, CfgError::LinkError));
    w.sim.tick();
    w.ctl.pump(&w.sim).unwrap();
    let mut seen = Vec::new();
    while let Some(ev) = w.ctl.take_event() {
        seen.push(ev);
    }
    assert!(matches!(seen[0], Event::Notification(n) if n.error == CfgError::PcieWake && n.acked));
    assert!(
        matches!(seen[1], Event::Notification(n) if n.error == CfgError::LinkError && !n.acked)
    );
    w.sim.tick();
    assert_eq!(w.sim.with_device(|m, _| m.stats().notify_acks), 1);
    // The CM only logs them.
    for ev in seen {
        let c = w.sim.run(w.dom.handle(&w.sim, &mut w.ctl, ev)).unwrap();
        assert_eq!(c, thunderbolt::cm::Changes::default());
    }
}

#[test]
fn lost_events_trigger_a_rescan() {
    let mut w = up(ModelConfig::default());
    // Unplug the dock and flood the queue so the unplug event is lost.
    w.sim.with_device(|m, _| m.flood_events(20));
    w.sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    let c = settle(&mut w);
    assert!(c.rescanned, "{c:?}");
    assert_eq!(c.removed, 1);
    assert_eq!(w.dom.topology().len(), 1);
}

#[test]
fn without_host_reset_the_cm_scans_what_is_there() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let mut config = config_for(&cfg);
    config.host_reset = false;
    let mut w = world_with(cfg, &config);
    let c = bring_up(&mut w, &pci);
    assert_eq!(c.added, 1);
    let stats = w.sim.with_device(|m, _| m.stats());
    assert_eq!((stats.port_resets, stats.host_resets), (0, 0));
    assert!(w.dom.find(dock_route()).is_some());
    assert_eq!(w.dom.tunnels().count(), 1);
}

#[test]
fn a_v2_nhi_resets_the_host_router() {
    let cfg = ModelConfig {
        nhi_version: 0x40,
        host_usb4_version: 2,
        ..ModelConfig::default()
    };
    let w = up(cfg);
    assert!(w.nhi.detected().host_reset);
    let stats = w.sim.with_device(|m, _| m.stats());
    assert_eq!((stats.host_resets, stats.port_resets), (1, 0));
    // The dock came back by its plug event.
    assert!(w.dom.find(dock_route()).is_some());
    assert!(w.sim.events().iter().any(|e| e.contains("HostReset")));
    let _ = ms(0);
}

#[test]
fn plug_on_a_secondary_lane_or_upstream_is_ignored() {
    let mut w = up(ModelConfig::default());
    let dock = w.dom.find(dock_route()).unwrap();
    let ev = |route, port| {
        Event::Hotplug(thunderbolt::ctl::Hotplug {
            route,
            port,
            unplug: false,
            acked: true,
        })
    };
    for (route, port) in [
        (Route::ROOT, 2),
        (dock_route(), 1),
        (Route::ROOT, 40),
        (Route::new(0x7).unwrap(), 1),
    ] {
        let c = w
            .sim
            .run(w.dom.handle(&w.sim, &mut w.ctl, ev(route, port)))
            .unwrap();
        assert_eq!(c, thunderbolt::cm::Changes::default(), "{route}:{port}");
    }
    assert_eq!(w.dom.find(dock_route()), Some(dock));
}
