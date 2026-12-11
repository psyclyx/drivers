//! `probe::audit::sync` over UAS on the model host (which fences and
//! rings a doorbell for every transfer it is handed, as an HCD does): the
//! command and status IUs and the sense data are synced for the device
//! before they are handed over and for the CPU before they are read, at
//! SuperSpeed (streams) and high speed (Read/Write Ready IUs), through
//! enumeration, `uas_probe`, the bring-up command set, a CHECK CONDITION
//! and a write and read back.

#![allow(clippy::missing_panics_doc, clippy::many_single_char_names)]

mod common;

use common::*;
use hw::DmaBuffer;
use probe::{audit, decode};
use scsi::Command;
use usb::wire::ch9::Speed;
use usb_model::ModelConfig;
use usb_model::uas::UasConfig;
use usb_uas::{Config, Uas};

fn scenario(speed: Speed) {
    let mut w = world_with(
        ModelConfig {
            queue_depth: 64,
            ..ModelConfig::default()
        },
        speed,
        UasConfig::default(),
        |h| h,
    );
    let mut u = w.uas::<32>(Config::LINUX);
    let mut io = w.alloc(Uas::<32>::IOBUF_SIZE);
    let mut buf = w.alloc(4096);
    for cmd in [
        Command::test_unit_ready(),
        Command::inquiry(36),
        Command::read_capacity10(),
        // Past the end: CHECK CONDITION with sense.
        Command::read10(100_000, 1, false, 512),
    ] {
        let f = w.command(&mut u, &mut io, &req(&cmd, &buf)).unwrap();
        buf.sync_for_cpu(0, f.transferred as usize);
        let _ = bytes(&buf, f.transferred as usize);
    }
    buf.write_bytes(0, &[0x3c; 1024]);
    buf.sync_for_device(0, 1024);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::write10(9, 2, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(9, 2, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    buf.sync_for_cpu(0, 1024);
    assert_eq!(bytes(&buf, 1024), vec![0x3c; 1024]);

    let t = w.sim.records();
    // The trace has what the auditor needs: fences, syncs both ways.
    let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
    assert!(
        c.fences > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0,
        "{c}"
    );
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    let unsynced: Vec<_> = audit::sync(&t, &[]).collect();
    for x in &unsynced {
        let (from, to) = match *x {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(6), read),
        };
        eprintln!("{x}\n{}", decode::with(&[]).span(&t, from, to));
    }
    assert_eq!(unsynced, [], "uas: DMA accesses without cache maintenance");
}

#[test]
fn streams_bring_up_and_io_are_synced() {
    scenario(Speed::Super);
}

#[test]
fn ready_iu_bring_up_and_io_are_synced() {
    scenario(Speed::High);
}
