//! UAS at SuperSpeed with streams against the model disk: binding and
//! stream allocation, the SCSI bring-up set, several commands in flight
//! finishing out of order, CHECK CONDITION with auto-sense and data
//! unlinking, Response IUs (overlapped tag, invalid IU), a stalled data
//! pipe, a lost status and a bogus IU (timeout → ABORT TASK), LOGICAL
//! UNIT RESET, tag exhaustion, `NO_ATA_1X`, reset, disconnect, unbind.

#![allow(clippy::many_single_char_names)]

mod common;

use core::time::Duration;

use common::*;
use pure_hw::{DmaBuffer, Segment};
use pure_scsi::{Command, Lun, ReadCapacity10, ReadCapacity16, SenseKey, Status};
use pure_usb::wire::ch9::Speed;
use pure_usb_model::uas::{ServiceOrder, UasConfig};
use pure_usb_uas::wire::{ResponseCode, TmFunction};
use pure_usb_uas::{
    Config, Error, HostByte, Invalid, Request, Submitted, UasFlags, Wait, detect::PipeSource,
};

fn ss() -> (World<pure_usb_model::ModelHost>, pure_usb_uas::Uas<32>, D) {
    ss_with(UasConfig::default(), Config::LINUX)
}

fn ss_with(
    mc: UasConfig,
    cfg: Config,
) -> (World<pure_usb_model::ModelHost>, pure_usb_uas::Uas<32>, D) {
    let mut w = world(Speed::Super, mc);
    let u = w.uas::<32>(cfg);
    let iobuf = w.alloc(pure_usb_uas::Uas::<32>::IOBUF_SIZE);
    (w, u, iobuf)
}

#[test]
fn binds_with_streams_and_runs_the_bring_up_set() {
    let (mut w, mut u, mut io) = ss();
    assert!(u.uses_streams());
    assert_eq!(u.interface().alt, 1);
    assert_eq!(u.interface().source, PipeSource::Descriptors);
    assert_eq!(u.interface().pipes.addresses(), [0x01, 0x82, 0x83, 0x04]);
    // 2^8 streams on status/data-in/data-out; 254 usable, capped at 32.
    assert_eq!((u.qdepth(), u.can_queue(), u.tmf_tag()), (256, 32, 33));
    assert!(
        w.host_log()
            .iter()
            .any(|l| l.contains("alloc-streams") && l.ends_with(" 256"))
    );
    assert_eq!(w.disk(|d| d.alt), 1);
    assert_eq!(u.scsi_hints().queue_depth, 254);

    let mut buf = w.alloc(8192);
    let f = w
        .command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
        .unwrap();
    assert!(f.is_good());
    let f = w
        .command(&mut u, &mut io, &req(&Command::inquiry(36), &buf))
        .unwrap();
    assert!(f.is_good());
    assert_eq!((f.transferred, f.residue), (36, 0));
    assert_eq!(&bytes(&buf, 36)[8..16], b"PUREUAS ");
    w.command(&mut u, &mut io, &req(&Command::read_capacity10(), &buf))
        .unwrap();
    let rc = ReadCapacity10::parse(&bytes(&buf, 8)[..]).unwrap();
    assert_eq!((rc.last_lba, rc.block_len), (255, 512));
    w.command(&mut u, &mut io, &req(&Command::read_capacity16(32), &buf))
        .unwrap();
    let rc = ReadCapacity16::parse(&bytes(&buf, 32)[..]).unwrap();
    assert_eq!((rc.last_lba, rc.block_len), (255, 512));
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(7, 2, false, 512), &buf),
        )
        .unwrap();
    assert_eq!((f.transferred, f.residue), (1024, 0));
    let b = bytes(&buf, 1024);
    assert!(b[..512].iter().all(|&x| x == 7) && b[512..].iter().all(|&x| x == 8));
    // WRITE(16) then READ(16).
    buf.write_bytes(0, &[0x5a; 1536]);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::write16(100, 3, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    buf.write_bytes(0, &[0; 1536]);
    w.command(
        &mut u,
        &mut io,
        &req(&Command::read16(100, 3, false, 512), &buf),
    )
    .unwrap();
    assert!(bytes(&buf, 1536).iter().all(|&x| x == 0x5a));
    // Tags reuse the lowest free one: every command above ran as tag 1.
    assert!(w.disk(|d| d.commands.iter().all(|(t, _)| *t == 1)));
    assert!(u.is_idle());
}

#[test]
fn many_in_flight_finish_out_of_order() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig {
            order: ServiceOrder::Lifo,
            ..UasConfig::default()
        },
        Config::LINUX,
    );
    let bufs: Vec<D> = (0..8).map(|_| w.alloc(1024)).collect();
    let mut tags = Vec::new();
    for (i, b) in bufs.iter().enumerate() {
        let r = req(&Command::read10(10 + i as u32 * 2, 2, false, 512), b);
        match w.submit(&mut u, &mut io, &r).unwrap() {
            Submitted::Queued(t) => tags.push(t),
            Submitted::Done(f) => panic!("{f:?}"),
        }
    }
    assert_eq!(tags, (1..=8).collect::<Vec<u16>>());
    assert_eq!(u.in_flight(), 8);
    let done = w.collect(&mut u, &mut io, 8, Duration::from_millis(100));
    assert_eq!(done.len(), 8);
    assert!(done.iter().all(|f| f.is_good() && f.transferred == 1024));
    // The disk served them newest first; the driver reported them as they came.
    let order: Vec<u16> = done.iter().map(|f| f.tag).collect();
    assert_eq!(order, w.disk(|d| d.completed.clone()));
    assert_ne!(order, tags);
    assert_eq!(w.disk(|d| d.max_open), 8);
    for (i, b) in bufs.iter().enumerate() {
        let v = bytes(b, 1024);
        let lba = 10 + i * 2;
        assert!(
            v[..512].iter().all(|&x| x as usize == lba)
                && v[512..].iter().all(|&x| x as usize == lba + 1)
        );
    }
    assert!(u.is_idle());
}

#[test]
fn check_condition_carries_sense_and_unlinks_data() {
    let (mut w, mut u, mut io) = ss();
    let buf = w.alloc(512);
    // Past the end: CHECK CONDITION, LBA OUT OF RANGE; the disk never
    // sends the data, so the driver cancels the data-in transfer.
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(1000, 1, false, 512), &buf),
        )
        .unwrap();
    assert_eq!((f.host, f.status), (HostByte::Ok, Status::CheckCondition));
    let s = f.sense.unwrap();
    assert_eq!((s.sense_key, s.asc), (SenseKey::IllegalRequest, 0x21));
    assert_eq!((f.sense_len, f.sense_bytes[0], f.residue), (18, 0x70, 512));
    assert!(w.host_log().iter().any(|l| l.ends_with("0x83")));
    assert!(u.is_idle());
    // An unknown opcode.
    let mut c = Command::test_unit_ready();
    c.cdb.bytes[0] = 0xc7;
    let f = w.command(&mut u, &mut io, &req(&c, &buf)).unwrap();
    assert_eq!(f.sense.unwrap().asc, 0x20);
    // The disk still works.
    assert!(
        w.command(
            &mut u,
            &mut io,
            &req(&Command::read10(1, 1, false, 512), &buf)
        )
        .unwrap()
        .is_good()
    );
}

#[test]
fn failed_command_among_others_requeues_their_data() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig {
            order: ServiceOrder::Lifo,
            latency_ns: 2_000_000,
            ..UasConfig::default()
        },
        Config::LINUX,
    );
    let bufs: Vec<D> = (0..4).map(|_| w.alloc(512)).collect();
    // Tag 4 (served first) fails; its data-in is cancelled, which also
    // cancels tags 1..3's: they must be requeued and still complete.
    for (i, b) in bufs.iter().enumerate() {
        let lba = if i == 3 { 5000 } else { 20 + i as u32 };
        w.submit(
            &mut u,
            &mut io,
            &req(&Command::read10(lba, 1, false, 512), b),
        )
        .unwrap();
    }
    let done = w.collect(&mut u, &mut io, 4, Duration::from_millis(100));
    assert_eq!(done.len(), 4);
    for f in &done {
        if f.tag == 4 {
            assert_eq!(f.status, Status::CheckCondition);
        } else {
            assert!(f.is_good(), "{f:?}");
            let lba = 20 + usize::from(f.tag) - 1;
            assert!(
                bytes(&bufs[usize::from(f.tag) - 1], 512)
                    .iter()
                    .all(|&x| x as usize == lba)
            );
        }
    }
    assert!(
        w.host_log()
            .iter()
            .any(|l| l.contains("cancel") && l.ends_with("0x83"))
    );
    assert!(u.is_idle());
}

#[test]
fn response_ius_end_commands_with_did_error() {
    let (mut w, mut u, mut io) = ss();
    let buf = w.alloc(512);
    w.disk(|d| d.faults.overlapped_tag = true);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(0, 1, false, 512), &buf),
        )
        .unwrap();
    assert_eq!(
        (f.host, f.response),
        (HostByte::Error, Some(ResponseCode::OverlappedTag))
    );
    assert_eq!(f.residue, 512);
    w.disk(|d| d.faults.invalid_iu = true);
    let f = w
        .command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
        .unwrap();
    assert_eq!(f.response, Some(ResponseCode::InvalidInfoUnit));
    // A LUN the disk does not have: INCORRECT LUN → DID_BAD_TARGET.
    let f = w
        .command(
            &mut u,
            &mut io,
            &req_lun(1, &Command::test_unit_ready(), &buf),
        )
        .unwrap();
    assert_eq!(
        (f.host, f.response),
        (HostByte::BadTarget, Some(ResponseCode::IncorrectLun))
    );
    assert!(u.is_idle());
    assert!(
        w.command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
            .unwrap()
            .is_good()
    );
}

#[test]
fn stalled_data_pipe_is_cleared() {
    let (mut w, mut u, mut io) = ss();
    let buf = w.alloc(512);
    w.disk(|d| d.faults.stall_data_in = true);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(3, 1, false, 512), &buf),
        )
        .unwrap();
    assert_eq!(f.host, HostByte::Error);
    assert_eq!(f.status, Status::CheckCondition);
    assert_eq!(f.sense.unwrap().sense_key, SenseKey::AbortedCommand);
    assert_eq!(u.stats.data_errors, 1);
    assert!(!u.needs_recovery());
    // CLEAR_FEATURE(ENDPOINT_HALT) on 0x83 reached the device.
    let port = w.port;
    let cleared = w.model.with(|m, _| {
        m.device_mut(port)
            .unwrap()
            .requests
            .iter()
            .any(|r| r.request == 1 && r.request_type == 2 && r.index == 0x83)
    });
    assert!(cleared);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(3, 1, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    assert!(bytes(&buf, 512).iter().all(|&x| x == 3));
}

#[test]
fn lost_status_times_out_and_aborts_the_task() {
    let cfg = Config {
        timeouts: short_timeouts(),
        ..Config::LINUX
    };
    let (mut w, mut u, mut io) = ss_with(UasConfig::default(), cfg);
    let buf = w.alloc(512);
    w.disk(|d| d.faults.drop_status = true);
    let r = w.command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Command,
                ..
            })
        ),
        "{r:?}"
    );
    // ABORT TASK for tag 1 went out with the reserved tag.
    assert_eq!(w.disk(|d| d.tmfs.clone()), vec![(TmFunction::AbortTask, 1)]);
    assert_eq!(w.disk(|d| d.open_tasks()), 0);
    assert!(u.is_idle());
    // Tag 1 is usable again; its leftover status read takes the next IU.
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::read10(2, 1, false, 512), &buf),
        )
        .unwrap();
    assert!(f.is_good());
    assert_eq!(f.tag, 1);
}

#[test]
fn bogus_iu_is_counted_and_the_command_aborted() {
    let cfg = Config {
        timeouts: short_timeouts(),
        ..Config::LINUX
    };
    let (mut w, mut u, mut io) = ss_with(UasConfig::default(), cfg);
    let buf = w.alloc(512);
    w.disk(|d| d.faults.bogus_iu = true);
    let r = w.command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf));
    assert!(matches!(r, Err(Error::Timeout { .. })));
    assert_eq!(u.stats.bogus_iu, 1);
    assert!(
        w.command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
            .unwrap()
            .is_good()
    );
}

#[test]
fn abort_task_on_a_queued_command() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig {
            latency_ns: 50_000_000,
            ..UasConfig::default()
        },
        Config::LINUX,
    );
    let a = w.alloc(512);
    let b = w.alloc(512);
    w.submit(
        &mut u,
        &mut io,
        &req(&Command::read10(1, 1, false, 512), &a),
    )
    .unwrap();
    w.submit(
        &mut u,
        &mut io,
        &req(&Command::read10(2, 1, false, 512), &b),
    )
    .unwrap();
    let sim = w.sim.clone();
    let dev = w.device();
    let rc = sim
        .run(
            u.abort_task(&mut w.host, &sim, &w.usb, &dev, &mut io, 1, |f| {
                panic!("{f:?}")
            }),
        )
        .unwrap();
    assert_eq!(rc, ResponseCode::TmfComplete);
    assert_eq!(u.in_flight(), 1);
    assert!(u.state(1).is_none());
    // Tag 2's data transfer was cancelled with tag 1's and requeued.
    let done = w.collect(&mut u, &mut io, 1, Duration::from_millis(200));
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].tag, 2);
    assert!(done[0].is_good());
    assert!(bytes(&b, 512).iter().all(|&x| x == 2));
    // Not a tag in flight.
    let r = sim.run(u.abort_task(&mut w.host, &sim, &w.usb, &dev, &mut io, 9, |_| {}));
    assert_eq!(r, Err(Error::Invalid(Invalid::Tag(9))));
}

#[test]
fn logical_unit_reset_finishes_everything_with_did_reset() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig {
            latency_ns: 50_000_000,
            ..UasConfig::default()
        },
        Config::LINUX,
    );
    let bufs: Vec<D> = (0..5).map(|_| w.alloc(512)).collect();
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
    assert_eq!(got.len(), 5);
    assert!(got.iter().all(|f| f.host == HostByte::Reset));
    assert!(u.is_idle());
    assert_eq!(w.disk(|d| d.open_tasks()), 0);
    // The unit attention the reset raised.
    let s = w.alloc(18);
    let f = w
        .command(
            &mut u,
            &mut io,
            &req(&Command::request_sense(18, false), &s),
        )
        .unwrap();
    assert!(f.is_good());
    let v = bytes(&s, 18);
    assert_eq!((v[2], v[12]), (0x06, 0x29));
}

#[test]
fn tag_exhaustion_says_busy() {
    let mut w = world(
        Speed::Super,
        UasConfig {
            latency_ns: 5_000_000,
            ..UasConfig::default()
        },
    );
    let mut u = w.uas::<4>(Config::LINUX);
    let mut io = w.alloc(pure_usb_uas::Uas::<4>::IOBUF_SIZE);
    assert_eq!(u.can_queue(), 4);
    let buf = w.alloc(512);
    let r = req(&Command::read10(1, 1, false, 512), &buf);
    for t in 1..=4 {
        assert_eq!(w.submit(&mut u, &mut io, &r), Ok(Submitted::Queued(t)));
    }
    assert_eq!(w.submit(&mut u, &mut io, &r), Err(Error::Busy));
    let done = w.collect(&mut u, &mut io, 1, Duration::from_millis(50));
    assert_ne!(done.len(), 0);
    let freed = done.iter().map(|f| f.tag).min().unwrap();
    assert_eq!(w.submit(&mut u, &mut io, &r), Ok(Submitted::Queued(freed)));
    let left = 4 - done.len() + 1;
    let done = w.collect(&mut u, &mut io, left, Duration::from_millis(100));
    assert_eq!(done.len(), left);
    // The command helper refuses to run beside queued commands.
    w.submit(&mut u, &mut io, &r).unwrap();
    assert_eq!(
        w.command(&mut u, &mut io, &r),
        Err(Error::Invalid(Invalid::CommandsInFlight))
    );
    // And an IU buffer that is too small is refused.
    let mut small = w.alloc(64);
    w.collect(&mut u, &mut io, 1, Duration::from_millis(50));
    assert!(matches!(
        w.command(&mut u, &mut small, &r),
        Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
    ));
}

#[test]
fn no_ata_1x_fails_pass_through_locally() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig::default(),
        Config {
            flags: UasFlags::NO_ATA_1X,
            ..Config::LINUX
        },
    );
    let buf = w.alloc(512);
    let mut c = Command::test_unit_ready();
    c.cdb.bytes[0] = pure_scsi::opcode::ATA_16;
    c.cdb.len = 16;
    let r = w.submit(&mut u, &mut io, &req(&c, &buf)).unwrap();
    let Submitted::Done(f) = r else {
        panic!("{r:?}")
    };
    assert_eq!(f.status, Status::CheckCondition);
    assert_eq!(f.sense.unwrap().asc, 0x24);
    assert!(w.disk(|d| d.commands.is_empty()));
}

#[test]
fn reset_zaps_pending_and_reconfigures() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig {
            latency_ns: 50_000_000,
            ..UasConfig::default()
        },
        Config::LINUX,
    );
    let buf = w.alloc(512);
    for _ in 0..3 {
        w.submit(
            &mut u,
            &mut io,
            &req(&Command::read10(1, 1, false, 512), &buf),
        )
        .unwrap();
    }
    let sim = w.sim.clone();
    let dev = w.device();
    let mut got = Vec::new();
    sim.run(u.prepare_reset(&mut w.host, &sim, |f| got.push(f)))
        .unwrap();
    assert_eq!(got.len(), 3);
    assert!(got.iter().all(|f| f.host == HostByte::Reset));
    assert!(w.host_log().iter().any(|l| l.contains("free-streams")));
    // While resetting, new commands fail at once.
    let r = w
        .submit(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
        .unwrap();
    assert!(matches!(r, Submitted::Done(f) if f.host == HostByte::Error));
    // (The caller's port reset would go here.)
    let config = w.config.clone().unwrap();
    sim.run(u.post_reset(&mut w.host, &sim, &w.usb, &dev, &config, &mut w.alts))
        .unwrap();
    assert!(u.uses_streams());
    w.disk(|d| d.cfg.latency_ns = 100_000);
    assert!(
        w.command(&mut u, &mut io, &req(&Command::test_unit_ready(), &buf))
            .unwrap()
            .is_good()
    );
}

#[test]
fn disconnect_with_commands_pending() {
    let (mut w, mut u, mut io) = ss_with(
        UasConfig {
            latency_ns: 50_000_000,
            ..UasConfig::default()
        },
        Config::LINUX,
    );
    let bufs: Vec<D> = (0..4).map(|_| w.alloc(512)).collect();
    for b in &bufs {
        w.submit(
            &mut u,
            &mut io,
            &req(&Command::write10(1, 1, false, 512), b),
        )
        .unwrap();
    }
    let port = w.port;
    w.model.with(|m, _| m.detach(port));
    let sim = w.sim.clone();
    let mut got = Vec::new();
    sim.run(u.disconnect(&mut w.host, &sim, |f| got.push(f)));
    assert_eq!(got.len(), 4);
    assert!(got.iter().all(|f| f.host == HostByte::NoConnect));
    assert!(u.is_idle());
    // Nothing more can be submitted.
    assert_eq!(
        w.submit(&mut u, &mut io, &req(&Command::test_unit_ready(), &bufs[0])),
        Err(Error::Unsupported)
    );
}

#[test]
fn unbind_returns_to_bulk_only() {
    let (mut w, mut u, mut io) = ss();
    let sim = w.sim.clone();
    let dev = w.device();
    let config = w.config.clone().unwrap();
    sim.run(u.unbind(
        &mut w.host,
        &sim,
        &w.usb,
        &dev,
        &mut io,
        &config,
        &mut w.alts,
    ))
    .unwrap();
    assert_eq!(w.disk(|d| d.alt), 0);
    assert!(w.host_log().iter().any(|l| l.contains("free-streams")));
    // The Bulk-Only transport now works on altsetting 0.
    let mut bo = pure_usb::BulkOnly::probe(&config).unwrap();
    let mut iobuf = w.alloc(pure_usb::BulkOnly::IOBUF_SIZE);
    let data = w.alloc(36);
    let s = sim
        .run(bo.command(
            &mut w.host,
            &sim,
            &w.usb,
            &dev,
            &mut iobuf,
            0,
            Command::inquiry(36).cdb.as_bytes(),
            pure_usb::Data::In(Segment::new(data.bus_addr(), 36)),
        ))
        .unwrap();
    assert_eq!(s.transferred, 36);
    assert_eq!(&bytes(&data, 36)[8..16], b"PUREUAS ");
    assert_eq!(w.disk(|d| d.bot_commands), 1);
}

#[test]
fn request_helper_clamps_to_the_buffer() {
    let (w, _u, _io) = ss();
    let buf = w.alloc(100);
    let r = req(&Command::read10(0, 1, false, 512), &buf);
    assert_eq!(
        r.data,
        pure_usb::Data::In(Segment::new(buf.bus_addr(), 100))
    );
    let r = Request::new(0, &Command::test_unit_ready(), Segment::default());
    assert_eq!(r.data, pure_usb::Data::None);
}
