//! Enumeration scenarios against the bus model: root-port devices at
//! every speed, an external hub with children (route strings, TT), the
//! Linux request sequence, and the fault paths of `hub_port_connect`.

mod common;

use core::time::Duration;

use common::*;
use usb::enumerate::{self, DeviceState};
use usb::host::{HostController, PortOp};
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::port_feature;
use usb::{Error, HubKind, Protocol};
use usb_model::{Fault, ModelConfig, VirtualDevice};

#[test]
fn high_speed_storage_on_a_root_port() {
    let mut w = world();
    w.attach(1, hs_storage(64));
    w.bring_up().unwrap();
    assert_eq!(w.devices.len(), 1);
    let (dev, cfg) = &w.devices[0];
    assert_eq!(dev.speed, Speed::High);
    assert_eq!(dev.state, DeviceState::Configured);
    assert_eq!(dev.configuration, 1);
    assert_eq!(dev.ep0_max_packet, 64);
    assert_eq!(dev.topology.root_port, 1);
    assert_eq!(dev.level, 1);
    assert_ne!(dev.address, 0);
    assert_eq!(cfg.interfaces()[0].desc.class, 8);
    assert_eq!(cfg.endpoints().len(), 2);
    assert_eq!(cfg.notices, 0);
    // The device saw Linux's sequence: GET_DESCRIPTOR(64) first (new
    // scheme on USB 2), the full 18 bytes, the config header then all of
    // it, and SET_CONFIGURATION(1).
    let reqs = w
        .host
        .with(|m, _| m.device_mut(1).unwrap().requests.clone());
    let gd = |r: &SetupPacket| r.request == 6 && r.request_type == 0x80;
    let first = reqs.iter().find(|r| gd(r)).unwrap();
    assert_eq!((first.value >> 8, first.length), (1, 64));
    assert!(
        reqs.iter()
            .any(|r| gd(r) && r.value == 0x0100 && r.length == 18)
    );
    assert!(
        reqs.iter()
            .any(|r| gd(r) && r.value == 0x0200 && r.length == 9)
    );
    assert!(reqs.iter().any(|r| r.request == 9 && r.value == 1));
    // The root port went through a reset.
    let log = w.host.with(|m, _| m.log.clone());
    assert!(
        log.iter()
            .any(|l| l == &format!("root 1 {:?}", PortOp::Set(port_feature::RESET)))
    );
}

#[test]
fn full_speed_keyboard_fixes_ep0_and_low_speed_waits_longer() {
    let mut w = world();
    w.attach(2, VirtualDevice::keyboard(Speed::Full));
    w.attach(3, VirtualDevice::mouse(Speed::Low));
    w.bring_up().unwrap();
    assert_eq!(w.devices.len(), 2);
    let kb = w.find(0x0627, 0x0001).unwrap().0;
    assert_eq!(kb.speed, Speed::Full);
    // Full speed: guessed 64, device says 8.
    assert_eq!(kb.ep0_max_packet, 8);
    let ms = w.find(0x0627, 0x0002).unwrap().0;
    assert_eq!(ms.speed, Speed::Low);
    assert_eq!(ms.ep0_max_packet, 8);
}

#[test]
fn superspeed_device_reads_bos_and_uses_the_old_scheme() {
    let mut w = world();
    // Port 5 is the first USB 3 port of the default model.
    w.attach(5, VirtualDevice::storage(Speed::Super, 16));
    w.bring_up().unwrap();
    let (dev, cfg) = &w.devices[0];
    assert_eq!(dev.speed, Speed::Super);
    assert_eq!(dev.ep0_max_packet, 512);
    assert!(dev.bos.is_some_and(|b| b.ss_cap.is_some()));
    // SuperSpeed endpoints come with (synthesised or real) companions.
    assert!(cfg.endpoints().iter().all(|e| e.companion.is_some()));
    // USB 3 never uses the 64-byte first read.
    let reqs = w
        .host
        .with(|m, _| m.device_mut(5).unwrap().requests.clone());
    assert!(!reqs.iter().any(|r| r.request == 6 && r.length == 64));
}

#[test]
fn devices_behind_an_external_hub_get_route_strings_and_tt() {
    let mut w = world();
    let mut hub = VirtualDevice::hub(Speed::High, 4);
    {
        let h = hub.as_hub_mut().unwrap();
        h.ports[1].device = Some(Box::new(VirtualDevice::keyboard(Speed::Full)));
        h.ports[1].change = 1;
        h.ports[3].device = Some(Box::new(hs_storage(8)));
        h.ports[3].change = 1;
    }
    w.attach(1, hub);
    w.bring_up().unwrap();
    assert_eq!(w.hubs.len(), 2);
    assert_eq!(w.devices.len(), 3);
    let (hubdev, _) = w.devices[0].clone();
    assert!(hubdev.is_hub());
    let hi = w.hub_of(&hubdev).unwrap();
    assert!(matches!(w.hubs[hi].kind, HubKind::External { .. }));
    assert_eq!(w.hubs[hi].ports(), 4);
    assert!(w.hubs[hi].tt.is_some());
    let kb = w.find(0x0627, 0x0001).unwrap().0;
    assert_eq!(kb.topology.root_port, 1);
    assert_eq!(kb.topology.route_string, 2);
    assert_eq!(kb.topology.depth, 1);
    assert_eq!(kb.topology.parent, Some(hubdev.handle));
    // A full-speed device behind a high-speed hub goes through its TT.
    assert_eq!(kb.topology.tt.map(|t| (t.0, t.1)), Some((hubdev.handle, 2)));
    let disk = w.find(0x46f4, 0x0001).unwrap().0;
    assert_eq!(disk.topology.route_string, 4);
    assert!(disk.topology.tt.is_none());
    assert_eq!(disk.level, 2);
    // The host was told it is a hub.
    let hub_ports_powered = w.host.with(|m, _| {
        let h = m.device_mut(1).unwrap().as_hub_mut().unwrap();
        h.ports.iter().all(|p| p.powered)
    });
    assert!(hub_ports_powered);
}

#[test]
fn empty_ports_are_left_alone() {
    let mut w = world();
    w.bring_up().unwrap();
    assert_eq!(w.devices.len(), 0);
    // Every root port powered.
    assert!(w.host.with(|m, _| m.root.iter().all(|p| p.powered)));
}

#[test]
fn a_stalled_descriptor_read_is_retried() {
    let mut w = world();
    let mut d = hs_storage(8);
    d.faults.stall_next_control = true;
    w.attach(1, d);
    w.bring_up().unwrap();
    assert_eq!(w.devices.len(), 1);
}

#[test]
fn enable_slot_failure_retries_then_succeeds() {
    let mut w = world();
    w.attach(1, hs_storage(8));
    w.host.inject(Fault::EnableFails);
    w.bring_up().unwrap();
    assert_eq!(w.devices.len(), 1);
}

#[test]
fn address_failures_exhaust_retries() {
    let mut w = world();
    w.attach(1, hs_storage(8));
    for _ in 0..32 {
        w.host.inject(Fault::AddressFails);
    }
    let r = w.bring_up();
    assert_eq!(r.unwrap_err(), Error::Device(usb::Fault::EnumerationFailed));
}

#[test]
fn a_vanished_host_reports_controller_gone() {
    let mut w = world();
    w.attach(1, hs_storage(8));
    w.host.vanish();
    let r = w.bring_up();
    assert!(usb::ErrorExt::is_gone(&r.unwrap_err()));
}

#[test]
fn disconnect_releases_the_slot_and_reconnect_enumerates_again() {
    let mut w = world();
    w.attach(1, hs_storage(8));
    w.bring_up().unwrap();
    let (mut dev, _) = w.devices.pop().unwrap();
    // Unplug: the port reports a connect change, the event loop sees it.
    w.host.with(|m, _| m.detach(1));
    let changes = w.host.take_port_changes();
    assert_ne!(changes & (1 << 1), 0);
    let sim = w.sim.clone();
    let mut root = w.hubs[0];
    let ev = sim
        .run(root.port_event(&mut w.host, &sim, &w.cfg, &mut w.scratch, 1, false))
        .unwrap();
    assert!(ev.connect_change);
    sim.run(enumerate::disconnect(
        &mut root,
        &mut w.host,
        &sim,
        &w.cfg,
        &mut dev,
    ))
    .unwrap();
    assert_eq!(dev.state, DeviceState::NotAttached);
    assert_eq!(root.attached & (1 << 1), 0);
    let r = sim
        .run(enumerate::port_connect(
            &mut root,
            &mut w.host,
            &sim,
            &w.cfg,
            &mut w.scratch,
            1,
            ev.status,
            ev.change,
        ))
        .unwrap();
    assert!(matches!(r, enumerate::Connect::Nothing));
    // Plug a keyboard in its place.
    w.host
        .with(|m, _| m.attach(1, VirtualDevice::keyboard(Speed::Full)));
    w.hubs[0] = root;
    w.service(0, 1 << 1).unwrap();
    assert_eq!(w.devices.len(), 1);
    assert_eq!(w.devices[0].0.descriptor.vendor_id, 0x0627);
}

#[test]
fn over_current_is_cleared_and_reported() {
    let mut w = world();
    w.bring_up().unwrap();
    w.host.inject(Fault::OverCurrent(2));
    let sim = w.sim.clone();
    let mut root = w.hubs[0];
    let ev = sim
        .run(root.port_event(&mut w.host, &sim, &w.cfg, &mut w.scratch, 2, false))
        .unwrap();
    assert!(ev.over_current);
    // The model clears the condition with C_OVER_CURRENT, so it does not persist.
    assert!(!ev.over_current_persists);
    let (_, change) = w.host.root_port_status(2).unwrap();
    assert_eq!(change.0, 0);
}

#[test]
fn strings_read_through_the_language_table() {
    let mut w = world();
    w.attach(1, hs_storage(8));
    w.bring_up().unwrap();
    let (mut dev, _) = w.devices[0].clone();
    let sim = w.sim.clone();
    let n = sim
        .run(enumerate::get_string(
            &mut w.host,
            &sim,
            &w.cfg,
            &mut dev,
            &mut w.scratch,
            1,
        ))
        .unwrap();
    let raw = bytes(&w.scratch, n as usize);
    let s = usb::wire::StringDescriptor::new(&raw).unwrap();
    let mut out = [0u8; 64];
    let len = s.copy_utf8(&mut out);
    assert_eq!(&out[..len], b"halos-usb-model");
    assert_eq!(dev.string_langid, Some(0x0409));
}

#[test]
fn no_configuration_is_a_protocol_error() {
    // A hub has its config; a device with bNumConfigurations=0 does not
    // exist in the model, so check the pure rule instead.
    let mut w = world();
    w.attach(1, hs_storage(8));
    w.bring_up().unwrap();
    let mut dev = w.devices[0].0;
    dev.descriptor.num_configurations = 0;
    assert_eq!(
        enumerate::num_configurations(&dev),
        Err(Error::from(Protocol::NoConfigurations))
    );
    dev.quirks = usb::Quirks::FORCE_ONE_CONFIG;
    assert_eq!(enumerate::num_configurations(&dev), Ok(1));
    let _ = Duration::ZERO;
    let _ = ModelConfig::default();
}
#[test]
fn five_hubs_and_one_final_device() {
    fn chain(mut child: VirtualDevice) -> VirtualDevice {
        for _ in 0..5 {
            let mut hub = VirtualDevice::hub(Speed::High, 1);
            let port = &mut hub.as_hub_mut().unwrap().ports[0];
            port.device = Some(Box::new(child));
            port.change = 1;
            child = hub;
        }
        child
    }
    let mut allowed = world();
    allowed.attach(1, chain(hs_storage(8)));
    allowed.bring_up().unwrap();
    let path = allowed.devices.last().unwrap().0.topology;
    assert!(path.valid());
    assert_eq!(path.depth, 5);
    assert_eq!(path.route_string, 0x1_1111);
    let mut excess = world();
    excess.attach(1, chain(VirtualDevice::hub(Speed::High, 1)));
    assert_eq!(excess.bring_up(), Err(usb::Unsupported::Topology.into()));
    assert_eq!(excess.hubs.len(), 6);
}
