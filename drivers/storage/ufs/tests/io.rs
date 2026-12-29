//! Data-path scenarios: SCSI over the legacy list and MCQ queues.

mod common;

use common::*;
use hw::{DmaBuffer, Fence};
use scsi::{Command, Inquiry, ReadCapacity16, Sense, SenseKey};
use sim::Access;
use ufs::queue::Outcome;
use ufs::regs;
use ufs::wire::desc::{flag_idn, query_opcode};
use ufs::wire::utrd::ocs;
use ufs::{IssueError, McqQueues, Queue, Quirks, Segment, Tag};
use ufs_model::{Executed, Fault, ModelConfig, OPR_BASE};

const BS: u32 = 4096;

#[test]
fn write_then_read_back_4k() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 7);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::write10(10, 1, false, BS),
        &[seg(&out)],
    );
    assert!(c.outcome(Quirks::NONE).is_good(), "{c:?}");
    assert_eq!(c.resid(), 0);
    let inb = alloc(&sim, 4096);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::read10(10, 1, false, BS),
        &[seg(&inb)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    assert_eq!(read_all(&inb), read_all(&out));
    assert_eq!(
        sim.with_device(|d, _| d.lu0()[10 * 4096..11 * 4096].to_vec()),
        read_all(&out)
    );
}

#[test]
fn doorbell_follows_a_dma_write_fence() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    sim.clear_trace();
    let buf = alloc(&sim, 4096);
    let tag = list.reserve().unwrap();
    list.issue(
        &sim,
        tag,
        0,
        &Command::read10(0, 1, false, BS),
        false,
        &[seg(&buf)],
    )
    .unwrap();
    let t = sim.trace();
    let db = find_write(&t, regs::REG_UTP_TRANSFER_REQ_DOOR_BELL.offset, |v| {
        v == 1 << tag.0
    })
    .unwrap();
    assert_eq!(t[db - 1], Access::Fence(Fence::DmaWrite));
    assert_eq!(t.len(), db + 1, "issue is one MMIO store");
    assert!(!list.has_completions());
    let c = wait_tag(&sim, &mut list, tag, ms(1)).unwrap();
    assert!(c.outcome(Quirks::NONE).is_good());
}

#[test]
fn scatter_gather_across_segments() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let mut parts: Vec<_> = (0..4).map(|_| alloc(&sim, 2048)).collect();
    for (i, p) in parts.iter_mut().enumerate() {
        fill(p, i as u32);
    }
    let segs: Vec<Segment> = parts.iter().map(seg).collect();
    let c = run_scsi(&sim, &mut list, &Command::write16(20, 2, false, BS), &segs);
    assert!(c.outcome(Quirks::NONE).is_good());
    let back = alloc(&sim, 8192);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::read16(20, 2, false, BS),
        &[seg(&back)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    let want: Vec<u8> = parts.iter().flat_map(read_all).collect();
    assert_eq!(read_all(&back), want);
}

#[test]
fn inquiry_and_capacity() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let buf = alloc(&sim, 4096);
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::inquiry(36),
        &[Segment::new(buf.bus_addr(), 36)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    let mut b = [0u8; 36];
    buf.read_bytes(0, &mut b);
    let inq = Inquiry::parse(&b[..]).unwrap();
    assert!(inq.peripheral_type.is_block());
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::read_capacity16(32),
        &[Segment::new(buf.bus_addr(), 32)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    let mut b = [0u8; 32];
    buf.read_bytes(0, &mut b);
    let rc = ReadCapacity16::parse(&b[..]).unwrap();
    assert_eq!((rc.last_lba, rc.block_len), (255, 4096));
}

#[test]
fn check_condition_carries_sense() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let buf = alloc(&sim, 4096);
    let tag = list.reserve().unwrap();
    list.issue(
        &sim,
        tag,
        0,
        &Command::read10(1000, 1, false, BS),
        false,
        &[seg(&buf)],
    )
    .unwrap();
    let c = wait_tag(&sim, &mut list, tag, ms(1)).unwrap();
    assert_eq!(
        c.outcome(Quirks::NONE),
        Outcome::Status {
            status: scsi::Status::CheckCondition,
            sense: true,
            exception: false
        }
    );
    let (s, n) = list.sense(tag);
    assert_eq!(n, 18);
    let s = Sense::normalize(&s[..n]).unwrap();
    assert_eq!((s.sense_key, s.asc), (SenseKey::IllegalRequest, 0x21));
    // An injected one.
    sim.with_device(|d, _| d.inject(Fault::CheckCondition(6, 0x29, 0)));
    let c = run_scsi(&sim, &mut list, &Command::test_unit_ready(), &[]);
    assert!(matches!(
        c.outcome(Quirks::NONE),
        Outcome::Status { sense: true, .. }
    ));
    // Other LUNs do not exist.
    let tag = list.reserve().unwrap();
    list.issue(&sim, tag, 3, &Command::test_unit_ready(), false, &[])
        .unwrap();
    let c = wait_tag(&sim, &mut list, tag, ms(1)).unwrap();
    let (s, n) = list.sense(tag);
    assert_eq!(Sense::normalize(&s[..n]).unwrap().asc, 0x25);
    assert_eq!(c.header.lun, 3);
}

#[test]
fn ocs_errors_map_to_host_errors() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    sim.with_device(|d, _| d.inject(Fault::Ocs(ocs::FATAL_ERROR)));
    let c = run_scsi(&sim, &mut list, &Command::test_unit_ready(), &[]);
    assert!(matches!(
        c.outcome(Quirks::NONE),
        Outcome::Error { ocs: 7, .. }
    ));
    sim.with_device(|d, _| d.inject(Fault::Ocs(ocs::ABORTED)));
    let c = run_scsi(&sim, &mut list, &Command::test_unit_ready(), &[]);
    assert_eq!(c.outcome(Quirks::NONE), Outcome::Requeue { ocs: 6 });
}

#[test]
fn many_tags_in_flight_complete_in_one_scan() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let bufs: Vec<_> = (0..31).map(|_| alloc(&sim, 4096)).collect();
    let mut tags = Vec::new();
    for (i, b) in bufs.iter().enumerate() {
        let tag = list.reserve().expect("tag");
        list.issue(
            &sim,
            tag,
            0,
            &Command::read10(i as u32, 1, false, BS),
            false,
            &[seg(b)],
        )
        .unwrap();
        tags.push(tag);
    }
    assert_eq!(list.reserve(), None, "tag 0 is kept for device management");
    assert_eq!(list.in_flight().count_ones(), 31);
    sim.advance(ms(1));
    let got: Vec<_> = list.completions(&sim).collect();
    assert_eq!(got.len(), 31);
    assert!(got.iter().all(|c| c.outcome(Quirks::NONE).is_good()));
    assert!(list.is_idle());
    // One doorbell read for the whole scan.
    sim.clear_trace();
    let _ = list.completions(&sim).count();
    assert!(sim.trace().is_empty(), "nothing in flight: no MMIO at all");
}

#[test]
fn issue_checks() {
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(ModelConfig::default());
    let cmd = Command::test_unit_ready();
    assert_eq!(
        list.issue(&sim, Tag(5), 0, &cmd, false, &[]),
        Err(IssueError::NotReserved)
    );
    assert_eq!(
        list.issue(&sim, Tag(40), 0, &cmd, false, &[]),
        Err(IssueError::TagOutOfRange)
    );
    let t = list.reserve().unwrap();
    let nine = [Segment::new(hw::BusAddr(0x2000_0000), 4096); 9];
    assert_eq!(
        list.issue(&sim, t, 0, &cmd, false, &nine),
        Err(IssueError::TooManySegments)
    );
    let odd = [Segment::new(hw::BusAddr(0x2000_0000), 6)];
    assert!(matches!(
        list.issue(&sim, t, 0, &cmd, false, &odd),
        Err(IssueError::Segment(_))
    ));
    list.issue(&sim, t, 0, &cmd, false, &[]).unwrap();
    assert_eq!(
        list.issue(&sim, t, 0, &cmd, false, &[]),
        Err(IssueError::TagBusy)
    );
}

#[test]
fn mcq_bring_up_and_io_on_two_queues() {
    let (sim, _ctrl, mut qs, _dev, _tasks, info) = ready_mcq(ModelConfig::mcq(), 2, 8);
    assert_eq!(info.model(), "halos-ufs model");
    sim.with_device(|d, _| {
        assert!(d.mcq_mode());
        assert!(d.queue_enabled(0) && d.queue_enabled(1));
        assert_eq!((d.mcq_cfg() >> 8) & 0x1ff, 15, "MAC = 16 - 1");
    });
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 3);
    let t = qs[1].reserve().unwrap();
    assert_eq!(t, Tag(9), "queue 1 owns tags 8..16 and keeps 8");
    qs[1]
        .issue(
            &sim,
            t,
            0,
            &Command::write10(5, 1, false, BS),
            false,
            &[seg(&out)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[1], 1, ms(1));
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].tag, t);
    assert!(c[0].outcome(Quirks::NONE).is_good());
    let back = alloc(&sim, 4096);
    let t = qs[0].reserve().unwrap();
    qs[0]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(5, 1, false, BS),
            false,
            &[seg(&back)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[0], 1, ms(1));
    assert!(c[0].outcome(Quirks::NONE).is_good());
    assert_eq!(read_all(&back), read_all(&out));
    // The SQ doorbell is a byte offset; the CQ head was written back.
    let tr = sim.trace();
    assert!(find_write(&tr, OPR_BASE + 4, |v| v == 32).is_some());
    assert!(find_write(&tr, OPR_BASE + 0x1C, |v| v % 32 == 0 && v != 0).is_some());
}

#[test]
fn mcq_ring_wraps_many_times() {
    let (sim, _ctrl, mut qs, _dev, _tasks, _info) = ready_mcq(ModelConfig::mcq(), 1, 4);
    let buf = alloc(&sim, 4096);
    for i in 0..40u32 {
        let mut tags = Vec::new();
        for _ in 0..3 {
            let t = qs[0].reserve().unwrap();
            qs[0]
                .issue(
                    &sim,
                    t,
                    0,
                    &Command::read10(i % 200, 1, false, BS),
                    false,
                    &[seg(&buf)],
                )
                .unwrap();
            tags.push(t);
        }
        let c = wait_q(&sim, &mut qs[0], 3, ms(1));
        assert_eq!(c.len(), 3, "round {i}");
        assert!(c.iter().all(|c| c.outcome(Quirks::NONE).is_good()));
    }
}

#[test]
fn mcq_device_management_defers_other_completions() {
    let (sim, ctrl, mut qs, mut dev, _tasks, _info) = ready_mcq(ModelConfig::mcq(), 1, 8);
    let buf = alloc(&sim, 4096);
    let t = qs[0].reserve().unwrap();
    qs[0]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(0, 1, false, BS),
            false,
            &[seg(&buf)],
        )
        .unwrap();
    // A query while the read is in flight: its completion lands first in
    // the CQ and must not be lost.
    let v = sim
        .run(ctrl.query_flag(
            &sim,
            &mut dev,
            &mut McqQueues { queues: &mut qs },
            query_opcode::READ_FLAG,
            flag_idn::FDEVICEINIT,
            0,
        ))
        .unwrap();
    assert!(!v);
    let c: Vec<_> = qs[0].completions(&sim).collect();
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].tag, t);
}

#[test]
fn mcq_with_tag_in_cqe() {
    let cfg = ModelConfig {
        version: 0x0410,
        ..ModelConfig::mcq()
    };
    let (sim, _ctrl, mut qs, _dev, _tasks, _info) = ready_mcq(cfg, 2, 4);
    assert!(qs[1].config().tag_in_cqe);
    let buf = alloc(&sim, 4096);
    let t = qs[1].reserve().unwrap();
    qs[1]
        .issue(
            &sim,
            t,
            0,
            &Command::read10(0, 1, false, BS),
            false,
            &[seg(&buf)],
        )
        .unwrap();
    let c = wait_q(&sim, &mut qs[1], 1, ms(1));
    assert_eq!(c[0].tag, t);
    assert!(sim.with_device(|d, _| {
        d.executed()
            .iter()
            .any(|e| matches!(e, Executed::Scsi { queue: Some(1), .. }))
    }));
}

#[test]
fn unit_attention_after_link_startup_is_reported_once() {
    let cfg = ModelConfig {
        unit_attention: true,
        ..ModelConfig::default()
    };
    let (sim, _ctrl, mut list, _dev, _tasks, _info) = ready(cfg);
    let buf = alloc(&sim, 4096);
    // INQUIRY is exempt.
    let c = run_scsi(
        &sim,
        &mut list,
        &Command::inquiry(36),
        &[Segment::new(buf.bus_addr(), 36)],
    );
    assert!(c.outcome(Quirks::NONE).is_good());
    let tag = list.reserve().unwrap();
    list.issue(&sim, tag, 0, &Command::test_unit_ready(), false, &[])
        .unwrap();
    let c = wait_tag(&sim, &mut list, tag, ms(1)).unwrap();
    assert!(matches!(
        c.outcome(Quirks::NONE),
        Outcome::Status { sense: true, .. }
    ));
    let (s, n) = list.sense(tag);
    let s = Sense::normalize(&s[..n]).unwrap();
    assert_eq!(
        (s.sense_key, s.asc, s.ascq),
        (SenseKey::UnitAttention, 0x29, 0)
    );
    let c = run_scsi(&sim, &mut list, &Command::test_unit_ready(), &[]);
    assert!(c.outcome(Quirks::NONE).is_good());
}

/// A dedicated device-management hardware queue (Linux 6.3–6.12's
/// `hba->dev_cmd_queue = &hba->uhq[0]`): queue 0 holds only the reserved
/// tag, so queries never share a ring with I/O; queue 1 carries the I/O.
/// No driver support is needed: the queue passed as `q` to a query is the
/// caller's choice, and `McqQueues` issues bring-up's on its first queue.
#[test]
fn mcq_dedicated_device_management_queue() {
    let (sim, mut ctrl) = world_with(ModelConfig::mcq(), mcq_config());
    let mut qs: Vec<Q> = [(0u8, 0u8, 1u8), (1, 1, 8)]
        .iter()
        .map(|&(i, base, depth)| {
            let c = ctrl.mcq_queue_config(i, base, depth, PRDT).unwrap();
            let (sq, cq) = (sim.alloc(c.sq_bytes(), 1024), sim.alloc(c.cq_bytes(), 1024));
            Q::new(c, sim.mmio(), sq, cq, sim.alloc(c.ucd_bytes(), 128)).unwrap()
        })
        .collect();
    let mut dev = make_dev(&sim, &ctrl);
    let mut tasks = make_tasks(&sim, &ctrl);
    sim.run(ctrl.bring_up(
        &sim,
        &mut McqQueues { queues: &mut qs },
        &mut dev,
        &mut tasks,
    ))
    .expect("bring up");
    assert_eq!(
        qs[0].reserve(),
        None,
        "the device-management queue has no I/O tags"
    );
    let mut out = alloc(&sim, 4096);
    fill(&mut out, 1);
    let t = qs[1].reserve().unwrap();
    qs[1]
        .issue(
            &sim,
            t,
            0,
            &Command::write10(2, 1, false, BS),
            false,
            &[seg(&out)],
        )
        .unwrap();
    let (dm, io) = qs.split_at_mut(1);
    // A query on queue 0 while the write is outstanding on queue 1.
    sim.run(ctrl.read_unit_desc(&sim, &mut dev, &mut dm[0], 0))
        .expect("unit descriptor");
    let c = wait_q(&sim, &mut io[0], 1, ms(1));
    assert!(c[0].outcome(Quirks::NONE).is_good());
    sim.with_device(|d, _| {
        let queues: Vec<_> = d
            .executed()
            .iter()
            .filter_map(|e| match e {
                Executed::Scsi { queue, .. } => Some(*queue),
                _ => None,
            })
            .collect();
        assert_eq!(queues, [Some(1)], "I/O only on queue 1");
    });
}
