//! The data path over the model: reads and writes through chained SGLs,
//! sense data, residuals, missing devices, a full unit, moving the unit
//! between contexts, and hot-plug with event acks.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Segment};
use mpt3sas::error::{Error, Invalid};
use mpt3sas::io::{Completion, MessageUnit, Request};
use mpt3sas::queue::Choice;
use mpt3sas::wire::Outcome;
use mpt3sas::wire::event::DeviceChange;
use mpt3sas_model::{DeviceConfig, ModelConfig};
use scsi::{Command, Sense, SenseKey, Status};

#[test]
fn write_then_read_through_chains() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let max = up.mu.geometry().sgl.max_segments();
    assert_eq!(max, 1 + 4 * 7);
    for n in [1usize, 2, 3, 8, 9, max] {
        let len = n * 512;
        let data = pattern(len, n as u8);
        let src = filled(&sim, &data);
        let c = run(
            &sim,
            &mut up.mu,
            9,
            Command::write10(100, n as u16, false, 512),
            &split(&src, n, 512),
        );
        assert!(c.outcome.is_good(), "write {n}: {c:?}");
        let dst = sim.alloc(len, 4096);
        let c = run(
            &sim,
            &mut up.mu,
            9,
            Command::read10(100, n as u16, false, 512),
            &split(&dst, n, 512),
        );
        assert!(c.outcome.is_good(), "read {n}: {c:?}");
        assert_eq!(c.residual, 0);
        assert!(contents(&dst, len) == data, "{n} segments");
    }
    let too_many = split(&sim.alloc(512 * (max + 1), 4096), max + 1, 512);
    let e = up
        .mu
        .submit(
            &sim,
            &Request {
                dev_handle: 9,
                lun: 0,
                command: Command::read10(0, (max + 1) as u16, false, 512),
                data: &too_many,
                queue: 0,
            },
        )
        .unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::TooManySegments { .. })));
    assert_eq!(up.mu.outstanding(), 0, "the tag came back");
}

#[test]
fn check_condition_carries_autosense() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let dst = sim.alloc(512, 512);
    let c = run(
        &sim,
        &mut up.mu,
        10,
        Command::read10(1 << 30, 1, false, 512),
        &[Segment::new(dst.bus_addr(), 512)],
    );
    assert_eq!(
        c.outcome,
        Outcome::Done {
            status: Status::CheckCondition,
            sense: true
        }
    );
    assert!(c.sense_len >= 18);
    let mut sense = [0u8; 96];
    let n = up.mu.sense(c.smid, &mut sense);
    let s = Sense::normalize(&sense[..n]).unwrap();
    assert_eq!(s.sense_key, SenseKey::IllegalRequest);
}

#[test]
fn short_data_in_is_an_underrun_with_residual() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let buf = sim.alloc(255, 64);
    let c = run(
        &sim,
        &mut up.mu,
        9,
        Command::inquiry(255),
        &[Segment::new(buf.bus_addr(), 255)],
    );
    assert!(c.outcome.is_good(), "{c:?}");
    assert!(c.residual > 0 && c.residual < 255);
}

#[test]
fn a_missing_handle_is_no_connect() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let c = run(&sim, &mut up.mu, 0x55, Command::test_unit_ready(), &[]);
    assert_eq!(c.outcome, Outcome::NoConnect);
}

#[test]
fn a_full_unit_refuses_and_recovers() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, Choice { slots: 4, ..CHOICE });
    let req = Request {
        dev_handle: 9,
        lun: 0,
        command: Command::test_unit_ready(),
        data: &[],
        queue: 0,
    };
    let smids: Vec<u16> = (0..4).map(|_| up.mu.submit(&sim, &req).unwrap()).collect();
    assert_eq!(smids, [1, 2, 3, 4]);
    assert!(matches!(
        up.mu.submit(&sim, &req),
        Err(Error::Invalid(Invalid::QueueFull))
    ));
    let done = scsi(&reap(&sim, &mut up.mu));
    assert_eq!(done.len(), 4);
    assert_eq!(up.mu.outstanding(), 0);
    up.mu.submit(&sim, &req).unwrap();
}

#[test]
fn many_in_flight_wrap_the_reply_queue() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    let depth = up.mu.geometry().reply_post_depth;
    let req = Request {
        dev_handle: 10,
        lun: 0,
        command: Command::test_unit_ready(),
        data: &[],
        queue: 0,
    };
    let mut total = 0usize;
    while total < usize::from(depth) * 3 {
        for _ in 0..16 {
            up.mu.submit(&sim, &req).unwrap();
        }
        let c = scsi(&reap(&sim, &mut up.mu));
        assert_eq!(c.len(), 16);
        assert!(c.iter().all(|d| d.outcome.is_good()));
        total += 16;
    }
    sim.with_device(|m, _| assert_eq!(m.overflows(), (0, 0)));
}

#[test]
fn the_unit_moves_between_contexts_mid_io() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let up = bring_up(&sim, &mut ctrl, CHOICE);
    let mut mu = up.mu;
    let geo = *mu.geometry();
    let buf = sim.alloc(512, 512);
    let smid = mu
        .submit(
            &sim,
            &Request {
                dev_handle: 9,
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[Segment::new(buf.bus_addr(), 512)],
                queue: 0,
            },
        )
        .unwrap();
    let st = mu.state();
    let (rq, rp) = mu.into_buffers();
    let mut mu = MessageUnit::from_parts(ctrl.mmio_handle(), rq, rp, &geo, st).unwrap();
    assert!(mu.is_outstanding(smid));
    let c = scsi(&reap(&sim, &mut mu));
    assert_eq!(c[0].smid, smid);
    // A state that cannot be: an outstanding tag past the slots.
    let mut bad = mu.state();
    bad.outstanding = 1 << 20;
    let (rq, rp) = mu.into_buffers();
    assert!(matches!(
        MessageUnit::from_parts(ctrl.mmio_handle(), rq, rp, &geo, bad),
        Err(Error::Invalid(Invalid::MuState))
    ));
}

#[test]
fn hot_plug_adds_and_removes_with_acks() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, CHOICE);
    sim.with_device(|m, cx| m.add_device(cx, DeviceConfig::ssp(11, 4)));
    let c = reap(&sim, &mut up.mu);
    let ev: Vec<_> = c
        .iter()
        .filter_map(|c| match c {
            Completion::Event(e) => e.topology(),
            _ => None,
        })
        .collect();
    assert_eq!(ev.len(), 1);
    let ch: Vec<_> = ev[0].changes().collect();
    assert_eq!(ch, [DeviceChange::Added { handle: 11, phy: 4 }]);
    let mut page = sim.alloc(4096, 4096);
    let d = sim
        .run(ctrl.sas_device_page0(&sim, &mut up.mu, 11, &mut page, |_| {}))
        .unwrap();
    assert!(d.usable());
    assert_eq!(d.phy_num, 4);
    // The ack went out with the scan; its reply came back on the next one.
    sim.with_device(|m, _| assert_eq!(m.unacked(), []));
    // Unplug with a command held by the IOC.
    sim.with_device(|m, cx| m.inject(cx, mpt3sas_model::Inject::Hang));
    let smid = up
        .mu
        .submit(
            &sim,
            &Request {
                dev_handle: 11,
                lun: 0,
                command: Command::test_unit_ready(),
                data: &[],
                queue: 0,
            },
        )
        .unwrap();
    sim.with_device(|m, cx| m.remove_device(cx, 11));
    let c = reap(&sim, &mut up.mu);
    let s = scsi(&c);
    assert_eq!(s.len(), 1);
    assert_eq!((s[0].smid, s[0].outcome), (smid, Outcome::NoConnect));
    let removed: Vec<_> = c
        .iter()
        .filter_map(|c| match c {
            Completion::Event(e) => e.topology(),
            _ => None,
        })
        .flat_map(|t| t.changes().collect::<Vec<_>>())
        .collect();
    assert_eq!(removed, [DeviceChange::Removed { handle: 11, phy: 4 }]);
    sim.advance(Duration::from_millis(1));
    let _ = reap(&sim, &mut up.mu);
    sim.with_device(|m, _| assert_eq!(m.unacked(), []));
}
