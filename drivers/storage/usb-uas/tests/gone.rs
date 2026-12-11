//! Surprise removal of the host controller at every host operation
//! (`ModelHost::vanish_after(k)` through `usb_model::sweep`) over the
//! disk's enumeration, `uas_probe` (altsetting, streams) and the bring-up
//! command set with a write and a read, at SuperSpeed (streams) and high
//! speed (Read/Write Ready IUs). Each run must end in an error whose kind
//! is Gone: never a panic, never a hang, never `Ok`.

#![allow(clippy::missing_panics_doc, clippy::many_single_char_names)]

mod common;

use common::*;
use hw::DmaBuffer;
use hw::error::Kind;
use scsi::Command;
use usb::wire::ch9::Speed;
use usb_model::sweep::{End, run_bounded, sweep};
use usb_model::uas::UasConfig;
use usb_model::{ModelConfig, ModelHost};
use usb_uas::{Bound, Config, HostByte, Uas};

fn path(w: &mut World<ModelHost>) -> End {
    let start = w.sim.now();
    let sim = w.sim.clone();
    if let Err(e) = w.bring_up() {
        return End::err("bring_up", e.kind(), &e);
    }
    let mut u: Uas<32> = match w.bind::<32>(Config::LINUX) {
        Ok(Bound::Uas(u)) => u,
        Ok(Bound::BulkOnly(_, why)) => return End::err("bind: fell back", Kind::Device, &why),
        Err(e) => return End::err("bind", e.kind(), &e),
    };
    let mut io = w.alloc(Uas::<32>::IOBUF_SIZE);
    let mut buf = w.alloc(4096);
    let dev = w.device();
    let mut run = |w: &mut World<ModelHost>, what: &'static str, r: &usb_uas::Request| {
        match run_bounded(
            &sim,
            start,
            u.command(&mut w.host, &sim, &w.usb, &dev, &mut io, r),
        ) {
            None => Err(End::Hung(what)),
            Some(Err(e)) => Err(End::err(what, e.kind(), &e)),
            // DID_NO_CONNECT: the command ended because the device or its
            // host is gone.
            Some(Ok(f)) if f.host == HostByte::NoConnect => Err(End::err(what, Kind::Gone, &f)),
            Some(Ok(f)) if !f.is_good() => Err(End::err(what, Kind::Device, &f)),
            Some(Ok(f)) => Ok(f),
        }
    };
    for (what, cmd) in [
        ("test unit ready", Command::test_unit_ready()),
        ("inquiry", Command::inquiry(36)),
        ("read capacity", Command::read_capacity10()),
    ] {
        if let Err(e) = run(w, what, &req(&cmd, &buf)) {
            return e;
        }
    }
    buf.write_bytes(0, &[0x5a; 1024]);
    buf.sync_for_device(0, 1024);
    if let Err(e) = run(w, "write", &req(&Command::write10(9, 2, false, 512), &buf)) {
        return e;
    }
    match run(w, "read", &req(&Command::read10(9, 2, false, 512), &buf)) {
        Err(e) => e,
        Ok(f) if f.transferred != 1024 => End::err("read length", Kind::Device, &f),
        Ok(_) => End::Ok,
    }
}

fn sweep_at(speed: Speed) {
    let (total, bad) = sweep(|k| {
        let mut w = world_with(
            ModelConfig {
                queue_depth: 64,
                ..ModelConfig::default()
            },
            speed,
            UasConfig::default(),
            |h| h,
        );
        if let Some(k) = k {
            w.model.vanish_after(k);
        }
        let end = path(&mut w);
        (end, w.model.ops())
    });
    eprintln!("{total} host operations in a clean run");
    assert!(total > 30, "the sweep covers the path");
    assert!(
        bad.is_empty(),
        "{} of {total} not Gone: {bad:#?}",
        bad.len()
    );
}

#[test]
fn host_removal_at_every_operation_is_gone_with_streams() {
    sweep_at(Speed::Super);
}

#[test]
fn host_removal_at_every_operation_is_gone_without_streams() {
    sweep_at(Speed::High);
}
