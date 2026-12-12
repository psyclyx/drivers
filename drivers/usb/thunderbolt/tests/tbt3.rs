//! Thunderbolt 3 device routers behind the USB4 host: enumeration with
//! plug events, lane bonding, the link controller told the link is
//! configured, the TMU in bi-directional HiFi mode, the PCIe tunnel with
//! Titan Ridge's PCIe L1 and internal xHCI, unplug and replug, a chain
//! behind a USB4 dock, and putting the domain to sleep.

mod common;

use common::*;
use thunderbolt::tmu::Mode;
use thunderbolt::topology::PortRef;
use thunderbolt::tunnel::Kind;
use thunderbolt::wire::Route;
use thunderbolt::wire::config::{
    AdapterType, LcSxCtrl, PORT_CS_19, PortCs19, TB_LC_SX_CTRL, TB_PLUG_EVENTS_CS_1_DISABLES,
    TB_PLUG_EVENTS_USB_DISABLE,
};
use thunderbolt_model::{DeviceSpec, LC_CAP, ModelConfig, pci_config};

fn r1() -> Route {
    Route::ROOT.downstream(1).unwrap()
}

fn up(cfg: ModelConfig) -> World {
    let pci = pci_config(&cfg);
    let mut w = world(cfg);
    bring_up(&mut w, &pci);
    w
}

fn tbt3() -> ModelConfig {
    ModelConfig {
        devices: vec![(1, DeviceSpec::tbt3())],
        ..ModelConfig::default()
    }
}

/// The link controller registers of physical port `phys`: the model puts
/// them 0x20 past the capability, 0x100 apart.
fn sx_ctrl(phys: u16) -> u16 {
    LC_CAP + 0x20 + phys * 0x100 + TB_LC_SX_CTRL
}

#[test]
fn titan_ridge_is_enumerated_bonded_and_timed() {
    let w = up(tbt3());
    let id = w.dom.find(r1()).expect("Titan Ridge enumerated");
    let r = w.dom.topology().get(id).unwrap();
    assert!(!r.is_usb4());
    assert_eq!(r.generation, 3);
    assert!(!r.link_usb4, "TB3 link: no USB3 tunnel");
    assert_eq!((r.link_speed, r.link_width), (20, 2), "bonded at Gen 3");
    assert!(r.port(1).unwrap().bonded && r.port(2).unwrap().bonded);
    let root = w.dom.root().unwrap();
    assert!(w.dom.topology().port(PortRef::new(root, 1)).unwrap().bonded);
    assert!(w.sim.with_device(|m, _| m.bonded(Route::ROOT, 1)));
    // Plug events on, USB events off again (not an Alpine Ridge).
    let cs1 = w
        .sim
        .with_device(|m, _| m.router_dword(r1(), 0x51))
        .unwrap();
    assert_eq!(
        cs1 & TB_PLUG_EVENTS_CS_1_DISABLES,
        TB_PLUG_EVENTS_USB_DISABLE
    );
    // The link controller knows the upstream port is configured; the
    // host's USB4 port is configured.
    let sx = w
        .sim
        .with_device(|m, _| m.router_dword(r1(), sx_ctrl(0)))
        .unwrap();
    assert!(LcSxCtrl(sx).is_set(LcSxCtrl::L1C) && LcSxCtrl(sx).is_set(LcSxCtrl::UPSTREAM));
    let pc = w
        .sim
        .with_device(|m, _| m.port_dword(Route::ROOT, 1, 0x20 + PORT_CS_19))
        .unwrap();
    assert!(PortCs19(pc).is_set(PortCs19::PC));
    // The TMU runs bi-directional HiFi, synchronised with the host.
    assert_eq!(r.tmu.mode, Mode::HiFiBi);
    assert!(w.sim.with_device(|m, _| m.tmu_synced(r1())));
    assert_eq!(w.sim.with_device(|m, _| m.tmu_rate(r1())), Some(16));
    // No USB3 tunnel to a Thunderbolt 3 router.
    assert_eq!(w.dom.tunnels().count(), 0);
}

#[test]
fn titan_ridge_pcie_tunnel_connects_its_xhci() {
    let mut w = up(tbt3());
    let id = w.dom.find(r1()).unwrap();
    let c = w
        .sim
        .run(w.dom.authorize(&w.sim, &mut w.ctl, id))
        .expect("authorize");
    assert_eq!(c.tunnels_up, 1);
    let t = w.dom.tunnels().find(|t| t.kind == Kind::Pcie).unwrap();
    assert_eq!(t.dst, PortRef::new(id, 5));
    // Legacy credits on a bonded lane adapter: 32.
    let hop = t.paths[0].hops()[1];
    assert_eq!(hop.in_port, PortRef::new(id, 1));
    assert_eq!(hop.initial_credits, 32);
    assert!(w.sim.with_device(|m, _| m.pcie_link_up(r1())));
    assert!(w.sim.with_device(|m, _| m.xhci_connected(r1())));
    // PCIe L1 through the plug events capability: two bridge writes.
    assert_eq!(w.sim.with_device(|m, _| m.stats().pcie_bridge_writes), 2);
    assert_clean(&w);
    // Withdrawn: the xHCI first, then the tunnel.
    w.sim
        .run(w.dom.deauthorize(&w.sim, &mut w.ctl, id))
        .unwrap();
    assert!(!w.sim.with_device(|m, _| m.xhci_connected(r1())));
    assert!(!w.sim.with_device(|m, _| m.pcie_link_up(r1())));
    assert_clean(&w);
}

#[test]
fn unplug_unconfigures_the_parent_and_replug_bonds_again() {
    let mut w = up(tbt3());
    let id = w.dom.find(r1()).unwrap();
    w.sim.run(w.dom.authorize(&w.sim, &mut w.ctl, id)).unwrap();
    w.sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    let c = settle(&mut w);
    assert_eq!((c.removed, c.tunnels_down), (1, 1), "{c:?}");
    let pc = w
        .sim
        .with_device(|m, _| m.port_dword(Route::ROOT, 1, 0x20 + PORT_CS_19))
        .unwrap();
    assert!(!PortCs19(pc).is_set(PortCs19::PC), "host port unconfigured");
    let now = w.sim.now();
    assert!(
        w.sim
            .with_device(|m, _| m.plug(Route::ROOT, 1, &DeviceSpec::tbt3(), now))
    );
    let c = settle(&mut w);
    assert_eq!(c.added, 1);
    let id = w.dom.find(r1()).unwrap();
    assert_eq!(w.dom.topology().get(id).unwrap().link_width, 2);
    assert!(w.sim.with_device(|m, _| m.tmu_synced(r1())));
    assert_clean(&w);
}

#[test]
fn a_titan_ridge_behind_a_usb4_dock() {
    let cfg = ModelConfig {
        devices: vec![(1, DeviceSpec::dock().chain(DeviceSpec::tbt3()))],
        ..ModelConfig::default()
    };
    let mut w = up(cfg);
    let dock = w.dom.find(r1()).unwrap();
    let tr_route = r1().downstream(3).unwrap();
    let tr = w.dom.find(tr_route).expect("Titan Ridge below the dock");
    let r = w.dom.topology().get(tr).unwrap();
    assert_eq!((r.generation, r.link_width), (3, 2));
    // The dock's USB4 port to it is configured; the Titan Ridge's link
    // controller too.
    let pc = w
        .sim
        .with_device(|m, _| m.port_dword(r1(), 3, 0x20 + PORT_CS_19))
        .unwrap();
    assert!(PortCs19(pc).is_set(PortCs19::PC));
    for id in [dock, tr] {
        w.sim.run(w.dom.authorize(&w.sim, &mut w.ctl, id)).unwrap();
    }
    assert!(w.sim.with_device(|m, _| m.pcie_link_up(tr_route)));
    // Not directly below the host: no PCIe L1 writes.
    assert_eq!(w.sim.with_device(|m, _| m.stats().pcie_bridge_writes), 0);
    let r = w.dom.topology().get(tr).unwrap();
    assert_eq!(r.port(5).unwrap().kind, AdapterType::PcieUp);
    assert_clean(&w);
}

#[test]
fn suspend_puts_every_router_to_sleep() {
    let cfg = ModelConfig {
        devices: vec![(1, DeviceSpec::tbt3()), (3, DeviceSpec::dock())],
        ..ModelConfig::default()
    };
    let mut w = up(cfg);
    let c = w
        .sim
        .run(w.dom.suspend(&w.sim, &mut w.ctl))
        .expect("suspend");
    assert_eq!(c.tunnels_down, 0);
    assert_eq!(w.dom.state(), thunderbolt::cm::State::Suspended);
    for route in [Route::ROOT, r1(), Route::ROOT.downstream(3).unwrap()] {
        assert!(w.sim.with_device(|m, _| m.asleep(route)), "{route}");
    }
    // The Titan Ridge's plug events are off again.
    let cs1 = w
        .sim
        .with_device(|m, _| m.router_dword(r1(), 0x51))
        .unwrap();
    assert_eq!(
        cs1 & TB_PLUG_EVENTS_CS_1_DISABLES,
        TB_PLUG_EVENTS_CS_1_DISABLES
    );
    assert_clean(&w);
}
