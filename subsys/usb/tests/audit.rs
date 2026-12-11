//! `probe::audit::sync` over the core and its class drivers on the model
//! host, which fences and rings a doorbell for every transfer it is handed
//! (as an HCD does): every byte the core or a class driver writes into a
//! buffer before handing it over is synced for the device, and every byte
//! it reads back after a transfer is synced for the CPU. Hub and device
//! enumeration, a Bulk-Only disk's probe, write and read back, a boot
//! keyboard's start, LEDs and a report.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use std::time::Duration;

use common::world;
use hw::DmaBuffer;
use probe::{audit, decode};
use scsi::Command;
use usb::class::hid::BootInterface;
use usb::class::storage::BulkOnly;
use usb::host::{Transfer, transfer_msg};
use usb::wire::bot::CswStatus;
use usb::wire::ch9::Speed;
use usb::wire::hid::led;
use usb_model::VirtualDevice;

#[test]
fn enumeration_storage_and_hid_are_synced() {
    let mut w = world();
    let mut hub = VirtualDevice::hub(Speed::High, 4);
    {
        let h = hub.as_hub_mut().unwrap();
        h.ports[1].device = Some(Box::new(VirtualDevice::keyboard(Speed::Full)));
        h.ports[1].change = 1;
        h.ports[3].device = Some(Box::new(common::hs_storage(8)));
        h.ports[3].change = 1;
    }
    w.attach(1, hub);
    w.bring_up().unwrap();
    let sim = w.sim.clone();

    let (disk, dcfg) = w.find(0x46f4, 0x0001).unwrap();
    let mut bo = BulkOnly::probe(&dcfg).unwrap();
    let mut iobuf = w.alloc(BulkOnly::IOBUF_SIZE);
    let mut data = w.alloc(4096);
    sim.run(bo.get_max_lun(&mut w.host, &sim, &w.cfg, &disk, &mut iobuf))
        .unwrap();
    for cmd in [Command::inquiry(36), Command::read_capacity10()] {
        let s = sim
            .run(bo.execute(
                &mut w.host,
                &sim,
                &w.cfg,
                &disk,
                &mut iobuf,
                0,
                &cmd,
                data.bus_addr(),
            ))
            .unwrap();
        assert_eq!(s.status, CswStatus::Passed);
        data.sync_for_cpu(0, s.transferred as usize);
        let _ = common::bytes(&data, s.transferred as usize);
    }
    // A block layer fills the buffer and maps it for the device.
    data.write_bytes(0, &[0xa5; 512]);
    data.sync_for_device(0, 512);
    let s = sim
        .run(bo.execute(
            &mut w.host,
            &sim,
            &w.cfg,
            &disk,
            &mut iobuf,
            0,
            &Command::write10(3, 1, false, 512),
            data.bus_addr(),
        ))
        .unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    let s = sim
        .run(bo.execute(
            &mut w.host,
            &sim,
            &w.cfg,
            &disk,
            &mut iobuf,
            0,
            &Command::read10(3, 1, false, 512),
            data.bus_addr(),
        ))
        .unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    data.sync_for_cpu(0, 512);
    assert_eq!(common::bytes(&data, 512), vec![0xa5; 512]);

    let (kb, kcfg) = w.find(0x0627, 0x0001).unwrap();
    let k = BootInterface::probe(&kcfg, 0).unwrap();
    sim.run(k.start(&mut w.host, &sim, &w.cfg, &kb)).unwrap();
    let mut leds = w.alloc(8);
    sim.run(k.set_leds(&mut w.host, &sim, &w.cfg, &kb, &mut leds, led::CAPS_LOCK))
        .unwrap();
    w.host.with(|m, _| {
        let f = m.device_at(&kb.topology).unwrap().as_hid_mut().unwrap();
        f.reports.push_back(vec![0, 0, 4, 0, 0, 0, 0, 0]);
    });
    let report = w.alloc(8);
    let x = Transfer::new(
        k.endpoint.address,
        hw::Segment::new(report.bus_addr(), 8),
        1,
    );
    let ms = Duration::from_millis;
    let n = sim
        .run(transfer_msg(
            &mut w.host,
            &sim,
            kb.handle,
            x,
            ms(100),
            ms(1),
        ))
        .unwrap();
    assert_eq!(n, 8);
    report.sync_for_cpu(0, 8);
    assert_eq!(common::bytes(&report, 8)[2], 4);

    let t = sim.records();
    // The trace has what the auditor needs: fences, syncs both ways.
    let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
    assert!(
        c.fences > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0,
        "{c}"
    );
    let unfenced: Vec<_> = audit::fences(&t, &[]).collect();
    assert_eq!(unfenced, [], "the model host fences before its doorbell");
    let unsynced: Vec<_> = audit::sync(&t, &[]).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(6), read),
        };
        eprintln!("{u}\n{}", decode::with(&[]).span(&t, from, to));
    }
    assert_eq!(unsynced, [], "usb: DMA accesses without cache maintenance");
}
