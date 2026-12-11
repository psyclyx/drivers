//! The data path against the model: LD I/O and pass-through frames in
//! each SGL format, SCSI errors and sense, the reply queue's wrap, queue
//! limits, interrupts.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use megaraid_sas::ctrl::Config;
use megaraid_sas::error::{Error, Invalid};
use megaraid_sas::io::{Request, Target};
use megaraid_sas::wire::frame::cmd;
use megaraid_sas::wire::{MfiStatus, Outcome, SgeFormat};
use megaraid_sas_model::{Inject, ModelConfig};
use scsi::{Command, Inquiry, ReadCapacity10, Sense, SenseKey, Status};

const BLOCK: usize = 512;

fn segments(buf: &sim::SimDma<megaraid_sas_model::MegasasModel>, pieces: usize) -> Vec<Segment> {
    let n = buf.len() / pieces;
    (0..pieces)
        .map(|i| Segment::new(buf.bus_addr().offset((i * n) as u64), n as u32))
        .collect()
}

#[allow(clippy::large_types_passed_by_value)]
fn roundtrip(m: ModelConfig, cfg: Config, want: SgeFormat) {
    let (sim, mut ctrl) = world_with(m, cfg);
    let mut up = bring_up(&sim, &mut ctrl, 8);
    assert_eq!(ctrl.geometry().sge, want);
    let data = pattern(8 * BLOCK, 3);
    let src = filled(&sim, &data);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::write10(16, 8, false, 512),
        &segments(&src, 4),
    );
    assert!(c.outcome.is_good(), "{c:?}");
    let dst = sim.alloc(8 * BLOCK, 4096);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::read16(16, 8, false, 512),
        &segments(&dst, 2),
    );
    assert!(c.outcome.is_good(), "{c:?}");
    assert!(contents(&dst, 8 * BLOCK) == data, "read back differs");
    assert!(
        sim.with_device(|m, _| m.ld(0).store(0)[16 * BLOCK..24 * BLOCK] == data[..]),
        "disk contents differ"
    );
    sim.with_device(|m, _| {
        let io: Vec<_> = m
            .executed()
            .iter()
            .filter(|e| e.opcode.is_none() && e.cmd != cmd::INIT)
            .map(|e| e.cmd)
            .collect();
        assert_eq!(io, [cmd::LD_WRITE, cmd::LD_READ]);
    });
}

#[test]
fn write_read_back_ieee_sgl() {
    roundtrip(ModelConfig::default(), config(), SgeFormat::Skinny);
}

#[test]
fn write_read_back_sge64() {
    let m = ModelConfig {
        ieee: false,
        ..ModelConfig::default()
    };
    roundtrip(m, config(), SgeFormat::Sge64);
}

#[test]
fn write_read_back_sge32() {
    let m = ModelConfig {
        ieee: false,
        ..ModelConfig::default()
    };
    let cfg = Config {
        sge: SgeFormat::Sge32,
        ..config()
    };
    roundtrip(m, cfg, SgeFormat::Sge32);
}

#[test]
fn inquiry_and_read_capacity_pass_through() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let buf = sim.alloc(36, 64);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::inquiry(36),
        &[Segment::new(buf.bus_addr(), 36)],
    );
    assert!(c.outcome.is_good());
    let inq = Inquiry::parse(&contents(&buf, 36)[..]).unwrap();
    assert!(inq.peripheral_type.is_block());
    let cap = sim.alloc(8, 64);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::read_capacity10(),
        &[Segment::new(cap.bus_addr(), 8)],
    );
    assert!(c.outcome.is_good());
    let rc = ReadCapacity10::parse(&contents(&cap, 8)[..]).unwrap();
    assert_eq!(rc.block_len, 512);
    assert_eq!(rc.last_lba, 2047);
    let last = sim.with_device(|m, _| m.executed().last().copied().unwrap());
    assert_eq!(last.cmd, cmd::LD_SCSI_IO);
}

#[test]
fn out_of_range_read_returns_check_condition_with_sense() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let dst = sim.alloc(BLOCK, 4096);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::read10(5000, 1, false, 512),
        &[Segment::new(dst.bus_addr(), BLOCK as u32)],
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
    let n = up.q.sense(c.tag, &mut sense);
    let s = Sense::normalize(&sense[..n]).unwrap();
    assert_eq!(s.sense_key, SenseKey::IllegalRequest);
}

#[test]
fn missing_target_is_bad_target() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(9),
        Command::test_unit_ready(),
        &[],
    );
    assert_eq!(
        c.outcome,
        Outcome::BadTarget {
            mfi: MfiStatus::DEVICE_NOT_FOUND
        }
    );
}

#[test]
fn system_pd_pass_through() {
    let m = ModelConfig {
        pds: 1,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let data = pattern(BLOCK, 9);
    let src = filled(&sim, &data);
    let c = run(
        &sim,
        &mut up.q,
        Target::Physical(0),
        Command::write10(1, 1, false, 512),
        &[Segment::new(src.bus_addr(), BLOCK as u32)],
    );
    assert!(c.outcome.is_good());
    let last = sim.with_device(|m, _| m.executed().last().copied().unwrap());
    assert_eq!(last.cmd, cmd::PD_SCSI_IO);
}

#[test]
fn queue_limits() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, 4);
    let buf = sim.alloc(4 * BLOCK, 4096);
    let seg = [Segment::new(buf.bus_addr(), BLOCK as u32)];
    let req = Request {
        target: Target::Logical(0),
        lun: 0,
        command: Command::read10(0, 1, false, 512),
        data: &seg,
    };
    for _ in 0..4 {
        up.q.submit(&sim, &req).unwrap();
    }
    assert_eq!(
        up.q.submit(&sim, &req),
        Err(Error::from(Invalid::QueueFull))
    );
    let done = reap(&sim, &mut up.q);
    assert_eq!(done.len(), 4);
    assert_eq!(up.q.outstanding(), 0);
    let many = vec![seg[0]; up.q.max_segments() + 1];
    let r = up.q.submit(&sim, &Request { data: &many, ..req });
    assert!(matches!(
        r,
        Err(Error::Invalid(Invalid::TooManySegments { .. }))
    ));
}

#[test]
fn the_reply_queue_wraps() {
    let m = ModelConfig {
        fw_cmds: 8,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let mut up = bring_up(&sim, &mut ctrl, 6);
    let buf = sim.alloc(BLOCK, 4096);
    let seg = [Segment::new(buf.bus_addr(), BLOCK as u32)];
    let req = Request {
        target: Target::Logical(0),
        lun: 0,
        command: Command::read10(0, 1, false, 512),
        data: &seg,
    };
    let mut done = 0;
    for round in 0..20 {
        for _ in 0..=(round % 6) {
            up.q.submit(&sim, &req).unwrap();
        }
        done += reap(&sim, &mut up.q).len();
    }
    assert_eq!(done, (0..20).map(|r| r % 6 + 1).sum::<usize>());
    assert_eq!(sim.with_device(|m, _| m.reply_overflows()), 0);
    assert!(!up.q.is_desynced());
}

#[test]
fn qemu_posted_polled_contexts_are_skipped() {
    let m = ModelConfig {
        qemu: true,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(m);
    let mut up = bring_up(&sim, &mut ctrl, 8);
    // The PD and LD list DCMDs went to the reply queue too (interrupts
    // were on): the first reap skips them.
    let data = pattern(BLOCK, 1);
    let src = filled(&sim, &data);
    let c = run(
        &sim,
        &mut up.q,
        Target::Logical(0),
        Command::write10(0, 1, false, 512),
        &[Segment::new(src.bus_addr(), BLOCK as u32)],
    );
    assert!(c.outcome.is_good());
}

#[test]
fn a_producer_out_of_range_desyncs() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    sim.with_device(|m, cx| m.inject(cx, Inject::Producer(5000)));
    assert_eq!(up.q.completions(&sim).count(), 0);
    assert!(up.q.is_desynced());
    assert!(up.q.check().is_err());
}

#[test]
fn reply_interrupt_is_raised_and_acknowledged() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut up = bring_up(&sim, &mut ctrl, 8);
    let irq = ctrl.irq_handle();
    let _ = irq.take_irq();
    assert!(!sim.irq_asserted());
    let buf = sim.alloc(BLOCK, 4096);
    up.q.submit(
        &sim,
        &Request {
            target: Target::Logical(0),
            lun: 0,
            command: Command::read10(0, 1, false, 512),
            data: &[Segment::new(buf.bus_addr(), BLOCK as u32)],
        },
    )
    .unwrap();
    sim.advance(core::time::Duration::from_millis(1));
    assert!(sim.irq_asserted());
    let i = irq.take_irq();
    assert!(i.reply() && !i.fw_state_change());
    assert!(!sim.irq_asserted());
    assert_eq!(up.q.completions(&sim).count(), 1);
    assert_eq!(ctrl.on_irq(i), megaraid_sas::Health::Ok);
}
