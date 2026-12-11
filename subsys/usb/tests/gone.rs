//! Surprise removal of the host controller at every host operation
//! (`ModelHost::vanish_after(k)`, the model host's
//! `probe::fault::GoneAfter`, through `usb_model::sweep`): root hub
//! activation, an external hub, enumeration and configuration of the
//! devices behind it, a Bulk-Only disk's probe and a read, and a boot
//! keyboard's start and first report. Each run must end in an error whose
//! kind is Gone: never a panic, never a hang (bounded in virtual time),
//! never `Ok`.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

mod common;

use std::time::Duration;

use common::{World, world};
use hw::DmaBuffer;
use hw::error::Kind;
use scsi::Command;
use usb::class::hid::BootInterface;
use usb::class::storage::BulkOnly;
use usb::host::{Transfer, transfer_msg};
use usb::wire::bot::CswStatus;
use usb::wire::ch9::Speed;
use usb_model::VirtualDevice;
use usb_model::sweep::{End, run_bounded, sweep};

macro_rules! step {
    ($what:literal, $sim:expr, $start:expr, $fut:expr) => {
        match run_bounded($sim, $start, $fut) {
            None => return End::Hung($what),
            Some(Err(e)) => return End::err($what, e.kind(), &e),
            Some(Ok(v)) => v,
        }
    };
}

/// A high-speed hub with a disk and a keyboard behind it.
fn bus() -> World {
    let w = world();
    let mut hub = VirtualDevice::hub(Speed::High, 4);
    {
        let h = hub.as_hub_mut().unwrap();
        h.ports[1].device = Some(Box::new(VirtualDevice::keyboard(Speed::Full)));
        h.ports[1].change = 1;
        h.ports[3].device = Some(Box::new(common::hs_storage(8)));
        h.ports[3].change = 1;
    }
    w.attach(1, hub);
    w
}

fn path(w: &mut World) -> End {
    let start = w.now();
    if let Err(e) = w.bring_up() {
        return End::err("bring_up", e.kind(), &e);
    }
    if w.devices.len() != 3 {
        return End::err("bring_up: devices", Kind::Device, &w.devices.len());
    }
    let sim = w.sim.clone();
    let (disk, dcfg) = w.find(0x46f4, 0x0001).unwrap();
    let mut bo = BulkOnly::probe(&dcfg).unwrap();
    let mut iobuf = w.alloc(BulkOnly::IOBUF_SIZE);
    let data = w.alloc(4096);
    step!(
        "get_max_lun",
        &sim,
        start,
        bo.get_max_lun(&mut w.host, &sim, &w.cfg, &disk, &mut iobuf)
    );
    let s = step!(
        "read10",
        &sim,
        start,
        bo.execute(
            &mut w.host,
            &sim,
            &w.cfg,
            &disk,
            &mut iobuf,
            0,
            &Command::read10(2, 1, false, 512),
            data.bus_addr()
        )
    );
    if s.status != CswStatus::Passed || s.transferred != 512 {
        return End::err("read10 status", Kind::Device, &s);
    }
    let (kb, kcfg) = w.find(0x0627, 0x0001).unwrap();
    let k = BootInterface::probe(&kcfg, 0).unwrap();
    step!(
        "hid start",
        &sim,
        start,
        k.start(&mut w.host, &sim, &w.cfg, &kb)
    );
    // The first interrupt report.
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
    step!(
        "report",
        &sim,
        start,
        transfer_msg(&mut w.host, &sim, kb.handle, x, ms(100), ms(1))
    );
    End::Ok
}

#[test]
fn host_removal_at_every_operation_is_gone() {
    let (total, bad) = sweep(|k| {
        let mut w = bus();
        if let Some(k) = k {
            w.host.vanish_after(k);
        }
        let end = path(&mut w);
        (end, w.host.ops())
    });
    eprintln!("{total} host operations in a clean run");
    assert!(total > 50, "the sweep covers the path");
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}
