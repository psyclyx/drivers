//! External hubs over the controller's command and transfer rings.
//! Decode output slot dwords independently from the driver structures.
#![cfg(feature = "classes")]
use hw::{DmaBuffer, Segment, time::ms};
use scsi::Command;
use sim::{Sim, SimDma};
use usb::{
    BootInterface, BulkOnly, Config, Device, HostController, Hub, HubIrq, Speed, Transfer,
    TransferError, enumerate, host::transfer_msg, wire::bot::CswStatus,
};
use usb_model::VirtualDevice;
use xhci_model::{
    ModelConfig, XhciModel,
    audit::assert_audit_clean,
    fixture::{self, ConfigurationView, SimHost, enumerate_port},
};

type S = Sim<XhciModel>;
type D = SimDma<XhciModel>;
const CFG: Config = Config::LINUX;
const HUB: u32 = 1 << 26;
const MTT: u32 = 1 << 25;

fn world(hci_version: u16, csz64: bool) -> S {
    Sim::new(
        XhciModel::new(ModelConfig {
            hci_version,
            csz64,
            scratchpad_count: 0,
            ..ModelConfig::default()
        }),
        sim::DMA_BASE,
    )
}

fn activate(
    s: &S,
    host: &mut SimHost,
    scratch: &mut D,
    parent: &Hub,
    dev: &Device,
    config: &ConfigurationView,
) -> Hub {
    let interface = config.interfaces()[0].desc;
    let status = config
        .endpoints_of(interface.interface_number, 0)
        .next()
        .unwrap()
        .desc;
    let mut hub = s
        .run(Hub::configure(
            host,
            s,
            &CFG,
            scratch,
            dev,
            parent,
            interface.interface_number,
            interface.sub_class,
            &[status],
            config.desc.self_powered(),
        ))
        .unwrap();
    s.run(hub.activate(host, s, &CFG, scratch)).unwrap();
    let raw = slot(s, dev);
    assert_eq!(raw[0] >> 27, 3, "status EP1 IN still enabled");
    assert_ne!(raw[0] & HUB, 0);
    assert_eq!(raw[3] >> 27, 3);
    assert_eq!(raw[3] as u8, dev.address);
    hub
}

fn slot(s: &S, dev: &Device) -> [u32; 4] {
    s.with_device(|m, b| m.slot_context(b, dev.handle.0).unwrap())
}

fn packet(
    s: &S,
    host: &mut SimHost,
    d: &Device,
    buf: &D,
    count: u32,
) -> Result<u32, TransferError> {
    s.run(transfer_msg(
        host,
        s,
        d.handle,
        Transfer::new(0x81, Segment::new(buf.bus_addr(), count), 900),
        ms(10),
        ms(1),
    ))
}

fn disk(s: &S, host: &mut SimHost, scratch: &mut D, dev: &Device, cfg: &ConfigurationView) {
    let mut storage = BulkOnly::probe(cfg).unwrap();
    assert_eq!(
        s.run(storage.get_max_lun(host, s, &CFG, dev, scratch)),
        Ok(0)
    );
    let mut payload = s.alloc(512, 64);
    let pattern: [u8; 512] = core::array::from_fn(|i| (i as u8).wrapping_add(dev.address));
    payload.write_bytes(0, &pattern);
    payload.sync_for_device(0, 512);
    for cmd in [
        Command::write10(1, 1, false, 512),
        Command::read10(1, 1, false, 512),
    ] {
        let status = s
            .run(storage.execute(host, s, &CFG, dev, scratch, 0, &cmd, payload.bus_addr()))
            .unwrap();
        assert_eq!(
            (status.status, status.transferred, status.residue),
            (CswStatus::Passed, 512, 0)
        );
        if cmd == Command::write10(1, 1, false, 512) {
            payload.zero(0, 512);
            payload.sync_for_device(0, 512);
        }
    }
    let mut got = [0; 512];
    payload.sync_for_cpu(0, 512);
    payload.read_bytes(0, &mut got);
    assert_eq!(got, pattern);
}

fn keyboard(s: &S, host: &mut SimHost, scratch: &mut D, dev: &Device, cfg: &ConfigurationView) {
    let hid = BootInterface::probe(cfg, 0).unwrap();
    s.run(hid.start(host, s, &CFG, dev)).unwrap();
    s.run(hid.set_leds(host, s, &CFG, dev, scratch, 3)).unwrap();
    let report = [2, 0, 4, 0, 0, 0, 0, 0];
    s.with_device(|m, _| {
        let h = m
            .slot_function_mut(dev.handle.0)
            .unwrap()
            .as_hid_mut()
            .unwrap();
        assert!(h.boot_protocol);
        assert_eq!(h.leds, Some(3));
        h.reports.push_back(report.to_vec());
    });
    assert_eq!(packet(s, host, dev, scratch, 8), Ok(8));
    scratch.sync_for_cpu(0, 8);
    let mut got = [0; 8];
    scratch.read_bytes(0, &mut got);
    assert_eq!(got, report);
}

#[test]
fn mixed_speed_hotplug_and_translator_port_above_fifteen() {
    let s = world(0x0110, true);
    let mut root_hub = VirtualDevice::hub(Speed::High, 18);
    let h = root_hub.as_hub_mut().unwrap();
    h.multi_tt = true;
    h.think_time = 3;
    assert!(h.attach(2, VirtualDevice::storage(Speed::High, 4)));
    let mut f = fixture::enumerate(&s, root_hub);
    let root = Hub::root(&f.host);
    let mut hub = activate(&s, &mut f.host, &mut f.scratch, &root, &f.device, &f.config);
    let raw = slot(&s, &f.device);
    assert_ne!(raw[0] & MTT, 0);
    assert_eq!(raw[1] >> 24, 18);
    assert_eq!((raw[2] >> 16) & 3, 3);
    let (hd, hd_cfg) = enumerate_port(&s, &mut f.host, &mut hub, &mut f.scratch, 2);
    assert_eq!(slot(&s, &hd)[2] & 0xffff, 0);
    let changes = s.alloc(4, 64);
    let irq = Transfer::new(0x81, Segment::new(changes.bus_addr(), 3), 710);
    f.host.submit(&s, f.device.handle, irq).unwrap();
    disk(&s, &mut f.host, &mut f.scratch, &hd, &hd_cfg);
    assert!(f.host.take_completion(f.device.handle, 0x81).is_none());
    s.with_device(|m, _| {
        let h = m
            .slot_function_mut(f.device.handle.0)
            .unwrap()
            .as_hub_mut()
            .unwrap();
        assert!(h.multi_active);
        assert!(h.attach(17, VirtualDevice::keyboard(Speed::Full)));
    });
    // HS bInterval=12 selects 2^11 microframes. No second
    // doorbell is required after a NAK, even with no other activity.
    s.advance(ms(1));
    f.host.poll(&s);
    assert!(f.host.take_completion(f.device.handle, 0x81).is_none());
    s.advance(ms(256));
    f.host.poll(&s);
    let ev = f.host.take_completion(f.device.handle, 0x81).unwrap();
    assert_eq!(ev.status, Ok(()));
    assert_eq!(ev.transferred, 3);
    changes.sync_for_cpu(0, 3);
    assert_eq!(changes.read_u8(2), 2);
    assert_eq!(hub.irq(&CFG, Ok(1 << 17)), HubIrq::Changed(1 << 17));
    let (mut kb, kcfg) = enumerate_port(&s, &mut f.host, &mut hub, &mut f.scratch, 17);
    let raw = slot(&s, &kb);
    assert_eq!(raw[0] & 0x000f_ffff, 15);
    assert_ne!(raw[0] & MTT, 0);
    assert_eq!(raw[2] & 0xffff, u32::from(f.device.handle.0) | (17 << 8));
    keyboard(&s, &mut f.host, &mut f.scratch, &kb, &kcfg);
    assert_eq!(
        s.run(f.host.disable_device(&s, f.device.handle, ms(5))),
        Err(TransferError::Busy)
    );
    let report = s.alloc(8, 64);
    f.host
        .submit(
            &s,
            kb.handle,
            Transfer::new(0x81, Segment::new(report.bus_addr(), 8), 711),
        )
        .unwrap();
    s.advance(ms(1));
    s.with_device(|m, _| {
        let h = m
            .slot_function_mut(f.device.handle.0)
            .unwrap()
            .as_hub_mut()
            .unwrap();
        assert!(h.detach(17).is_some());
        assert!(h.attach(17, VirtualDevice::keyboard(Speed::Low)));
        assert!(m.slot_function_mut(kb.handle.0).is_none());
    });
    s.advance(ms(16));
    f.host.poll(&s);
    assert_eq!(
        f.host.take_completion(kb.handle, 0x81).unwrap().status,
        Err(TransferError::TransactionError)
    );
    s.run(enumerate::disconnect(
        &mut hub,
        &mut f.host,
        &s,
        &CFG,
        &mut kb,
    ))
    .unwrap();
    let (next, cfg) = enumerate_port(&s, &mut f.host, &mut hub, &mut f.scratch, 17);
    assert_eq!(next.handle, kb.handle);
    assert_eq!(next.speed, Speed::Low);
    keyboard(&s, &mut f.host, &mut f.scratch, &next, &cfg);
    disk(&s, &mut f.host, &mut f.scratch, &hd, &hd_cfg);
    assert_audit_clean(&s, f.host.controller().capabilities());
}

#[test]
fn inherited_tt_survives_full_speed_hub_and_child_reset() {
    let s = world(0x0100, false);
    let mut outer = VirtualDevice::hub(Speed::High, 4);
    let mut inner = VirtualDevice::hub(Speed::Full, 4);
    assert!(
        inner
            .as_hub_mut()
            .unwrap()
            .attach(4, VirtualDevice::keyboard(Speed::Low))
    );
    outer.as_hub_mut().unwrap().multi_tt = true;
    assert!(outer.as_hub_mut().unwrap().attach(3, inner));
    let mut f = fixture::enumerate(&s, outer);
    let root = Hub::root(&f.host);
    let mut high = activate(&s, &mut f.host, &mut f.scratch, &root, &f.device, &f.config);
    let (child, cfg) = enumerate_port(&s, &mut f.host, &mut high, &mut f.scratch, 3);
    let mut full = activate(&s, &mut f.host, &mut f.scratch, &high, &child, &cfg);
    let hub_context = slot(&s, &child);
    assert_eq!(hub_context[0] & MTT, 0);
    assert!(full.tt.is_none());
    let mut invalid = full.child_topology(&f.host, 4, Speed::Low);
    invalid.tt = Some((child.handle, 4, false));
    assert_eq!(
        s.run(f.host.enable_device(&s, invalid, Speed::Low, ms(5))),
        Err(TransferError::Unsupported)
    );
    let (leaf, cfg) = enumerate_port(&s, &mut f.host, &mut full, &mut f.scratch, 4);
    let raw = slot(&s, &leaf);
    assert_eq!(raw[0] & 0x000f_ffff, 0x43);
    assert_ne!(raw[0] & MTT, 0);
    assert_eq!(raw[2] & 0xffff, u32::from(f.device.handle.0) | (3 << 8));
    keyboard(&s, &mut f.host, &mut f.scratch, &leaf, &cfg);
    let mut reset = s
        .run(enumerate::port_init(
            &mut full,
            &mut f.host,
            &s,
            &CFG,
            &mut f.scratch,
            4,
            0,
            Some(&leaf),
        ))
        .unwrap();
    let cfg = s
        .run(enumerate::configure(
            &mut f.host,
            &s,
            &CFG,
            &mut reset,
            &mut f.scratch,
        ))
        .unwrap();
    assert_eq!(slot(&s, &child), hub_context);
    keyboard(&s, &mut f.host, &mut f.scratch, &reset, &cfg);
    assert_audit_clean(&s, f.host.controller().capabilities());
}

#[test]
fn superspeed_depth_and_bulk_data_on_two_tiers() {
    let s = world(0x0110, true);
    let mut a = VirtualDevice::hub(Speed::Super, 3);
    let mut b = VirtualDevice::hub(Speed::Super, 4);
    assert!(
        b.as_hub_mut()
            .unwrap()
            .attach(4, VirtualDevice::storage(Speed::Super, 4))
    );
    assert!(a.as_hub_mut().unwrap().attach(2, b));
    let mut f = fixture::enumerate(&s, a);
    let root = Hub::root(&f.host);
    let mut outer = activate(&s, &mut f.host, &mut f.scratch, &root, &f.device, &f.config);
    let (child, cfg) = enumerate_port(&s, &mut f.host, &mut outer, &mut f.scratch, 2);
    let mut inner = activate(&s, &mut f.host, &mut f.scratch, &outer, &child, &cfg);
    for (id, depth) in [(f.device.handle.0, 0), (child.handle.0, 1)] {
        s.with_device(|m, _| {
            assert_eq!(
                m.slot_function_mut(id).unwrap().as_hub_mut().unwrap().depth,
                Some(depth)
            );
        });
    }
    let (hd, cfg) = enumerate_port(&s, &mut f.host, &mut inner, &mut f.scratch, 4);
    assert_eq!(slot(&s, &hd)[0] & 0x000f_ffff, 0x42);
    assert_eq!(slot(&s, &hd)[2] & 0x3_ffff, 0);
    disk(&s, &mut f.host, &mut f.scratch, &hd, &cfg);
    assert_audit_clean(&s, f.host.controller().capabilities());
}

#[test]
fn legacy_hub_uses_evaluate_context() {
    let s = world(0x0095, false);
    let mut device = VirtualDevice::hub(Speed::High, 3);
    assert!(
        device
            .as_hub_mut()
            .unwrap()
            .attach(1, VirtualDevice::keyboard(Speed::Full))
    );
    let mut f = fixture::enumerate(&s, device);
    let root = Hub::root(&f.host);
    let mut hub = activate(&s, &mut f.host, &mut f.scratch, &root, &f.device, &f.config);
    let raw = slot(&s, &f.device);
    assert_eq!(raw[1] >> 24, 0);
    let (kb, cfg) = enumerate_port(&s, &mut f.host, &mut hub, &mut f.scratch, 1);
    keyboard(&s, &mut f.host, &mut f.scratch, &kb, &cfg);
    assert_audit_clean(&s, f.host.controller().capabilities());
}

#[test]
fn host_sleep_retires_disconnected_hub_and_child() {
    let s = world(0x0110, false);
    let mut device = VirtualDevice::hub(Speed::High, 3);
    assert!(
        device
            .as_hub_mut()
            .unwrap()
            .attach(1, VirtualDevice::keyboard(Speed::Full))
    );
    let mut f = fixture::enumerate(&s, device);
    let root = Hub::root(&f.host);
    let mut hub = activate(&s, &mut f.host, &mut f.scratch, &root, &f.device, &f.config);
    let (kb, _) = enumerate_port(&s, &mut f.host, &mut hub, &mut f.scratch, 1);
    s.run(f.host.suspend(&s, |_| true)).unwrap();
    s.with_device(|m, bus| {
        m.gate_power();
        m.detach(f.device.topology.root_port, bus);
    });
    assert_eq!(s.run(f.host.resume(&s, false)), Ok(xhci::Resume::Retained));
    for handle in [kb.handle, f.device.handle] {
        assert_eq!(
            s.run(f.host.reset_device(&s, handle, ms(5))),
            Err(TransferError::Disconnected)
        );
    }
    assert_eq!(
        s.run(f.host.disable_device(&s, f.device.handle, ms(5))),
        Err(TransferError::Busy)
    );
    for handle in [kb.handle, f.device.handle] {
        s.run(f.host.disable_device(&s, handle, ms(5))).unwrap();
    }
    assert_audit_clean(&s, f.host.controller().capabilities());
}
