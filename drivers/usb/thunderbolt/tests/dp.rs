//! DisplayPort tunnels: a monitor on a dock's DP OUT gets the host's DP
//! IN (resource allocated, capabilities exchanged and reduced to the
//! bandwidth the link has left after the USB3 tunnel gives back what it
//! does not use, three paths, DPRX read), bandwidth allocation mode and
//! the DPTX's requests, the teardown on monitor and dock unplug, the DPRX
//! timeout and delay, a monitor found while scanning, a Thunderbolt 3
//! DP OUT, two monitors, and the caller's explicit request.

mod common;

use common::*;
use hw::time::ms;
use thunderbolt::topology::PortRef;
use thunderbolt::tunnel::{DP_AUX_IN, DP_AUX_OUT, DP_VIDEO, Kind};
use thunderbolt::wire::Route;
use thunderbolt_model::{DeviceSpec, Fault, ModelConfig, Monitor, pci_config};

fn r1() -> Route {
    Route::ROOT.downstream(1).unwrap()
}

fn up(cfg: ModelConfig) -> World {
    let pci = pci_config(&cfg);
    let mut w = world(cfg);
    bring_up(&mut w, &pci);
    w
}

fn dp_tunnels(w: &World) -> Vec<thunderbolt::Tunnel> {
    w.dom
        .tunnels()
        .filter(|t| t.kind == Kind::Dp)
        .copied()
        .collect()
}

fn usb3_allocation(w: &World) -> Option<(u32, u32)> {
    w.dom
        .tunnels()
        .find(|t| t.kind == Kind::Usb3 && t.src.router == w.dom.root().unwrap())
        .and_then(|t| t.allocated)
}

fn plug_monitor(w: &mut World, route: Route, port: u8, m: Monitor) -> thunderbolt::cm::Changes {
    assert!(w.sim.with_device(|d, _| d.connect_monitor(route, port, m)));
    w.sim.tick();
    w.sim
        .run(w.dom.process(&w.sim, &mut w.ctl))
        .expect("process")
}

#[test]
fn a_monitor_on_a_dock_gets_a_tunnel_from_the_host() {
    let mut w = up(ModelConfig::default());
    assert_eq!(usb3_allocation(&w), Some((18_000, 18_000)));
    let c = plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    assert_eq!((c.tunnels_up, c.dp_pending), (1, 0), "{c:?}");
    let root = w.dom.root().unwrap();
    let dock = w.dom.find(r1()).unwrap();
    let t = dp_tunnels(&w);
    assert_eq!(t.len(), 1);
    let t = t[0];
    assert!(t.active);
    assert_eq!(
        (t.src, t.dst),
        (PortRef::new(root, 10), PortRef::new(dock, 9))
    );
    // Video HopID 9 and AUX HopID 8 at both adapters.
    assert_eq!(t.paths[DP_VIDEO].hops()[0].in_hop, 9);
    assert_eq!(t.paths[DP_AUX_OUT].hops()[0].in_hop, 8);
    assert_eq!(t.paths[DP_AUX_IN].hops().last().unwrap().next_hop, 8);
    // The first DP tunnel takes the second lane of the unbonded link;
    // with credit allocation its video hop there carries baMinDPmain NFC
    // credits.
    let hop = t.paths[DP_VIDEO].hops()[1];
    assert_eq!(hop.in_port, PortRef::new(dock, 2));
    let lane = w.sim.with_device(|m, _| m.port_dword(r1(), 2, 4)).unwrap();
    assert_eq!(lane & 0x3ff, 18);
    // A lane has 18 Gb/s; USB3 gave back all but 900 Mb/s (1350 with
    // PCIe's share), so the DP OUT's HBR3 x4 was reduced to HBR3 x2
    // (12.96 Gb/s), and the monitor trained HBR2 x2.
    let (in_route, in_port, link) = w
        .sim
        .with_device(|m, _| m.display(r1(), 9))
        .expect("streaming");
    assert_eq!((in_route, in_port), (Route::ROOT, 10));
    assert_eq!(
        link,
        Monitor {
            rate: 5400,
            lanes: 2
        }
    );
    assert_eq!(t.dp.max, (16_650, 16_650));
    // USB3 runs on the first lane, which DP does not cross: it takes all
    // of it back.
    assert_eq!(usb3_allocation(&w), Some((18_000, 18_000)));
    // Bandwidth allocation mode was offered: group 1, the estimate written,
    // and the DPTX enabled it once the DPRX read was done.
    assert_eq!(t.dp.group, 1);
    assert!(
        w.sim
            .with_device(|m, _| m.dp_estimated(Route::ROOT, 10))
            .unwrap()
            > 0
    );
    assert_clean(&w);
}

#[test]
fn a_bonded_dock_gives_the_monitor_its_full_link() {
    let cfg = ModelConfig {
        devices: vec![(1, DeviceSpec::dock().bondable())],
        ..ModelConfig::default()
    };
    let mut w = up(cfg);
    let dock = w.dom.find(r1()).unwrap();
    assert_eq!(w.dom.topology().get(dock).unwrap().link_width, 2);
    plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    let (_, _, link) = w.sim.with_device(|m, _| m.display(r1(), 9)).unwrap();
    assert_eq!(link, Monitor::HBR2_X4);
    assert_clean(&w);
}

#[test]
fn the_dptx_asks_for_bandwidth() {
    let mut w = up(ModelConfig::default());
    plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    // 8 Gb/s fits what the link has left once USB3 gives back.
    assert!(
        w.sim
            .with_device(|m, _| m.dptx_request(Route::ROOT, 10, 8000))
    );
    w.sim.tick();
    w.sim.run(w.dom.process(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(
        w.sim.with_device(|m, _| m.dp_allocated(Route::ROOT, 10)),
        Some(8000)
    );
    assert!(dp_tunnels(&w)[0].dp.bw_mode);
    // More than the tunnel's maximum fails: the old allocation is written
    // back.
    assert!(
        w.sim
            .with_device(|m, _| m.dptx_request(Route::ROOT, 10, 30_000))
    );
    w.sim.tick();
    w.sim.run(w.dom.process(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(
        w.sim.with_device(|m, _| m.dp_allocated(Route::ROOT, 10)),
        Some(8000)
    );
    assert!(w.sim.events().iter().any(|e| e.contains("DpTunnel")));
    assert_clean(&w);
}

#[test]
fn monitor_unplug_tears_down_and_usb3_takes_back() {
    let mut w = up(ModelConfig::default());
    plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    assert!(w.sim.with_device(|m, _| m.disconnect_monitor(r1(), 9)));
    w.sim.tick();
    let c = w.sim.run(w.dom.process(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(c.tunnels_down, 1, "{c:?}");
    assert_eq!(dp_tunnels(&w).len(), 0);
    assert_eq!(usb3_allocation(&w), Some((18_000, 18_000)));
    // The DP IN is disabled and its resource free again: a new monitor
    // gets it.
    let c = plug_monitor(&mut w, r1(), 9, Monitor::HBR3_X4);
    assert_eq!(c.tunnels_up, 1);
    assert_clean(&w);
}

#[test]
fn dock_unplug_takes_the_dp_tunnel_and_frees_the_resource() {
    let mut w = up(ModelConfig::default());
    plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    w.sim.with_device(|m, _| m.unplug(Route::ROOT, 1));
    let c = settle(&mut w);
    assert_eq!((c.removed, c.tunnels_down), (1, 2), "{c:?}");
    assert!(w.dom.tunnels().next().is_none());
    let root = w.dom.root().unwrap();
    let dp_in = w.dom.topology().port(PortRef::new(root, 10)).unwrap();
    assert!(dp_in.dp_resource && dp_in.group == 0);
    // Plugged back with the monitor still on it: found while scanning.
    let now = w.sim.now();
    assert!(
        w.sim
            .with_device(|m, _| m.plug(Route::ROOT, 1, &DeviceSpec::dock(), now))
    );
    w.sim
        .with_device(|m, _| m.connect_monitor(r1(), 9, Monitor::HBR2_X4));
    let c = settle(&mut w);
    assert_eq!(c.added, 1);
    assert_eq!(dp_tunnels(&w).len(), 1);
    assert_clean(&w);
}

#[test]
fn a_monitor_present_at_boot_is_found_by_the_scan() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let mut config = config_for(&cfg);
    config.host_reset = false;
    let mut w = world_with(cfg, &config);
    w.sim
        .with_device(|m, _| m.connect_monitor(r1(), 9, Monitor::HBR2_X4));
    let c = bring_up(&mut w, &pci);
    assert_eq!(c.added, 1);
    assert_eq!(dp_tunnels(&w).len(), 1, "{c:?}");
    assert!(w.sim.with_device(|m, _| m.display(r1(), 9)).is_some());
}

#[test]
fn a_dprx_read_that_never_completes_is_torn_down() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let config = fast_config(&cfg);
    let mut w = world_with(cfg, &config);
    bring_up(&mut w, &pci);
    w.sim.with_device(|m, _| m.inject(Fault::DprxNeverDone));
    let c = plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    assert_eq!((c.tunnels_up, c.dp_pending), (1, 1), "{c:?}");
    assert!(!dp_tunnels(&w)[0].active);
    // Past the bound the DP IN stops being a resource; the second DP IN
    // is tried, and fails the same way.
    for _ in 0..2 {
        w.sim.advance(ms(250));
        w.sim.run(w.dom.process(&w.sim, &mut w.ctl)).unwrap();
    }
    assert_eq!(dp_tunnels(&w).len(), 0);
    let root = w.dom.root().unwrap();
    for p in [10, 11] {
        assert!(
            !w.dom
                .topology()
                .port(PortRef::new(root, p))
                .unwrap()
                .dp_resource
        );
    }
    assert!(w.sim.events().iter().any(|e| e.contains("Dprx")));
    assert_clean(&w);
}

#[test]
fn a_slow_dprx_read_completes_on_a_later_process() {
    let cfg = ModelConfig {
        dprx_delay: ms(30),
        ..ModelConfig::default()
    };
    let mut w = up(cfg);
    let c = plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    assert_eq!(c.dp_pending, 1);
    w.sim.advance(ms(50));
    let c = w.sim.run(w.dom.process(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(c.dp_pending, 0);
    assert!(dp_tunnels(&w)[0].active);
    assert_clean(&w);
}

#[test]
fn two_monitors_on_a_titan_ridge() {
    let mut w = up(ModelConfig {
        devices: vec![(1, DeviceSpec::tbt3())],
        ..ModelConfig::default()
    });
    plug_monitor(&mut w, r1(), 7, Monitor::HBR2_X4);
    plug_monitor(&mut w, r1(), 8, Monitor::HBR2_X4);
    let t = dp_tunnels(&w);
    assert_eq!(t.len(), 2);
    let root = w.dom.root().unwrap();
    let srcs: Vec<_> = t.iter().map(|t| t.src.port).collect();
    assert!(srcs.contains(&10) && srcs.contains(&11));
    // Same two routers: one bandwidth group.
    assert!(t.iter().all(|t| t.dp.group == 1));
    for p in [7, 8] {
        let (r, _, link) = w.sim.with_device(|m, _| m.display(r1(), p)).unwrap();
        assert_eq!(r, Route::ROOT);
        // A bonded TB3 link (36 Gb/s) has room for both at HBR2 x4.
        assert_eq!(link, Monitor::HBR2_X4, "DP OUT {p}");
    }
    let _ = root;
    assert_clean(&w);
}

#[test]
fn tunnels_on_request_and_the_platform_policy() {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let mut config = config_for(&cfg);
    config.allowed.dp = false;
    let mut w = world_with(cfg, &config);
    bring_up(&mut w, &pci);
    let c = plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    assert_eq!(c.tunnels_up, 0, "DP tunnelling not allowed");
    let c = w.sim.run(w.dom.tunnel_dp(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(c.tunnels_up, 0);
    // Allowed (a new domain over the same hardware): the caller asks.
    let mut w = up(ModelConfig::default());
    w.sim
        .with_device(|m, _| m.connect_monitor(r1(), 9, Monitor::HBR2_X4));
    let c = w.sim.run(w.dom.tunnel_dp(&w.sim, &mut w.ctl)).unwrap();
    // The plug event has not been handled yet: the DP OUT is no resource.
    assert_eq!(c.tunnels_up, 0);
    w.sim.tick();
    let c = w.sim.run(w.dom.process(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(c.tunnels_up, 1);
    // Asking again finds nothing free.
    let c = w.sim.run(w.dom.tunnel_dp(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(c.tunnels_up, 0);
    assert_clean(&w);
}

#[test]
fn suspend_tears_down_dp() {
    let mut w = up(ModelConfig::default());
    plug_monitor(&mut w, r1(), 9, Monitor::HBR2_X4);
    let c = w.sim.run(w.dom.suspend(&w.sim, &mut w.ctl)).unwrap();
    assert_eq!(c.tunnels_down, 1);
    assert_eq!(dp_tunnels(&w).len(), 0);
    assert!(w.sim.with_device(|m, _| m.display(r1(), 9)).is_none());
    assert_clean(&w);
}
