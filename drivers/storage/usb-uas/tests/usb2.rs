//! UAS at high speed (no streams): tags without streams, data phases
//! announced by Read Ready / Write Ready IUs on the status pipe, status
//! reads as a pool any IU may land in, CHECK CONDITION, task management
//! and disconnect in that mode.

#![allow(clippy::many_single_char_names)]

mod common;

use core::time::Duration;

use common::*;
use hw::DmaBuffer;
use scsi::{Command, Lun, SenseKey, Status};
use usb::wire::ch9::Speed;
use usb_model::ModelConfig;
use usb_model::uas::{ServiceOrder, UasConfig};
use usb_uas::wire::{ResponseCode, TmFunction};
use usb_uas::{Config, HostByte, Submitted, Uas};

fn hs(mc: UasConfig) -> (World<usb_model::ModelHost>, Uas<32>, D) {
    let mut w = world_with(
        ModelConfig {
            queue_depth: 64,
            ..ModelConfig::default()
        },
        Speed::High,
        mc,
        |h| h,
    );
    let u = w.uas::<32>(Config::LINUX);
    let io = w.alloc(Uas::<32>::IOBUF_SIZE);
    (w, u, io)
}

#[test]
fn binds_without_streams() {
    let (mut w, mut u, mut io) = hs(UasConfig::default());
    assert!(!u.uses_streams());
    assert_eq!((u.qdepth(), u.can_queue()), (32, 30));
    assert!(!w.host_log().iter().any(|l| l.contains("alloc-streams")));
    let mut buf = w.alloc(4096);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(4, 4, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    assert_eq!(f.transferred, 2048);
    assert!(
        bytes(&buf, 2048)
            .chunks(512)
            .enumerate()
            .all(|(i, b)| b.iter().all(|&x| x as usize == 4 + i))
    );
    buf.write_bytes(0, &[0xc3; 1024]);
    assert!(
        w.command(
            &mut u,
            &mut io,
            &req(&Command::write10(50, 2, false, 512), &buf)
        )
        .unwrap()
        .is_good()
    );
    buf.write_bytes(0, &[0; 1024]);
    w.command(
        &mut u,
        &mut io,
        &req(&Command::read10(50, 2, false, 512), &buf),
    )
    .unwrap();
    assert!(bytes(&buf, 1024).iter().all(|&x| x == 0xc3));
    // One Read Ready per read, one Write Ready per write.
    assert_eq!(w.disk(|d| d.ready_ius), 3);
    // No-data commands need no Ready IU.
    assert!(
        w.command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
            .unwrap()
            .is_good()
    );
    assert_eq!(w.disk(|d| d.ready_ius), 3);
}

#[test]
fn many_in_flight_are_served_one_data_phase_at_a_time() {
    let (mut w, mut u, mut io) = hs(UasConfig {
        order: ServiceOrder::Shuffle(7),
        ..UasConfig::default()
    });
    let mut bufs: Vec<D> = (0..12).map(|_| w.alloc(1024)).collect();
    for (i, b) in bufs.iter_mut().enumerate() {
        let c = if i % 3 == 2 {
            b.write_bytes(0, &[0xa0 + i as u8; 1024]);
            Command::write10(100 + i as u32 * 2, 2, false, 512)
        } else {
            Command::read10(i as u32 * 2, 2, false, 512)
        };
        assert!(matches!(
            w.submit(&mut u, &mut io, &req(&c, b)),
            Ok(Submitted::Queued(_))
        ));
    }
    let done = w.collect(&mut u, &mut io, 12, Duration::from_millis(100));
    assert_eq!(done.len(), 12);
    assert!(done.iter().all(usb_uas::Finished::is_good));
    let order: Vec<u16> = done.iter().map(|f| f.tag).collect();
    assert_ne!(order, (1..=12).collect::<Vec<u16>>());
    for (i, b) in bufs.iter().enumerate() {
        if i % 3 != 2 {
            let v = bytes(b, 1024);
            assert!(v[..512].iter().all(|&x| x as usize == i * 2));
        }
    }
    for i in (2..12).step_by(3) {
        let lba = 100 + i * 2;
        assert!(w.disk(|d| {
            d.scsi.store(0)[lba * 512..(lba + 2) * 512]
                .iter()
                .all(|&x| x == 0xa0 + i as u8)
        }));
    }
    assert_eq!(w.disk(|d| d.ready_ius), 12);
    assert!(u.is_idle());
    assert_eq!(u.stats.unexpected, 0);
}

#[test]
fn check_condition_has_no_data_phase() {
    let (mut w, mut u, mut io) = hs(UasConfig::default());
    let buf = w.alloc(512);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(9999, 1, false, 512), &buf),
        )
        .unwrap();
    assert_eq!(f.status, Status::CheckCondition);
    assert_eq!(f.sense.unwrap().sense_key, SenseKey::IllegalRequest);
    assert_eq!(f.residue, 512);
    // Nothing to unlink: the data transfer was never submitted.
    assert!(!w.host_log().iter().any(|l| l.contains("cancel")));
    assert_eq!(w.disk(|d| d.ready_ius), 0);
}

#[test]
fn task_management_through_the_pooled_status_reads() {
    let (mut w, mut u, mut io) = hs(UasConfig {
        latency_ns: 50_000_000,
        ..UasConfig::default()
    });
    let bufs: Vec<D> = (0..3).map(|_| w.alloc(512)).collect();
    for b in &bufs {
        w.submit(&mut u, &mut io, &req(&Command::read10(1, 1, false, 512), b))
            .unwrap();
    }
    let sim = w.sim.clone();
    let dev = w.device();
    let mut got = Vec::new();
    let rc = sim
        .run(u.logical_unit_reset(
            &mut w.host,
            &sim,
            &w.usb,
            &dev,
            &mut io,
            Lun::from_u64(0),
            |f| {
                got.push(f);
            },
        ))
        .unwrap();
    assert_eq!(rc, ResponseCode::TmfComplete);
    assert_eq!(got.len(), 3);
    assert!(got.iter().all(|f| f.host == HostByte::Reset));
    assert_eq!(
        w.disk(|d| d.tmfs.clone()),
        vec![(TmFunction::LogicalUnitReset, 0)]
    );
    // Status reads left posted by the dropped commands take later IUs.
    w.disk(|d| d.set_latency_ns(100_000));
    let read6 = req(&Command::read10(6, 1, false, 512), &bufs[0]);
    // The reset left a unit attention (SPC-4 5.14): the first command
    // reports it, and the retry the midlayer makes succeeds.
    let f = w.command(&mut u, &mut io, &read6).unwrap();
    assert_eq!(f.status, scsi::Status::CheckCondition);
    assert_eq!(
        f.sense.map(|s| s.sense_key),
        Some(scsi::SenseKey::UnitAttention)
    );
    let f = w.command(&mut u, &mut io, &read6).unwrap();
    assert!(f.is_good());
    assert!(bytes(&bufs[0], 512).iter().all(|&x| x == 6));
}

#[test]
fn disconnect_in_usb2_mode() {
    let (mut w, mut u, mut io) = hs(UasConfig {
        latency_ns: 50_000_000,
        ..UasConfig::default()
    });
    let buf = w.alloc(512);
    for _ in 0..3 {
        w.submit(
            &mut u,
            &mut io,
            &req(&Command::read10(1, 1, false, 512), &buf),
        )
        .unwrap();
    }
    let port = w.port;
    w.model.with(|m, _| m.detach(port));
    let sim = w.sim.clone();
    let mut n = 0;
    sim.run(u.disconnect(&mut w.host, &sim, |f| {
        assert_eq!(f.host, HostByte::NoConnect);
        n += 1;
    }));
    assert_eq!(n, 3);
}
