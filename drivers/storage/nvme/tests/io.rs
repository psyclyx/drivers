//! The data path against the model: reads and writes across page
//! boundaries, PRP lists longer than a page, SGLs, flush, queue-full
//! behaviour, phase wrap over many ring laps, SQ head credit reclamation.

mod common;

use common::*;
use nvme::prp::{PageSize, Segment, build_prps, build_sgl};
use nvme::queue::QueueFull;
use nvme::wire::nvm::{self, DsmRange, dsm_attr};
use nvme::wire::{Cqe, Status};
use nvme_model::ModelConfig;
use sim::{DmaBuffer, Width};

fn pattern(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect()
}

#[test]
fn write_then_read_single_block() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    let mut t = transfer(&sim, 0, 512);
    let data = pattern(512, 1);
    t.data.write_bytes(0, &data);
    let c = run_io(&sim, &mut pair, &write_cmd(1, 7, 1, t.prps).with_cid(10));
    assert_ok(&c, 10);
    sim.with_device(|m, _| assert_eq!(&m.namespace(1)[7 * 512..8 * 512], &data[..]));

    let mut r = transfer(&sim, 0, 512);
    let c = run_io(&sim, &mut pair, &read_cmd(1, 7, 1, r.prps).with_cid(11));
    assert_ok(&c, 11);
    let mut got = vec![0u8; 512];
    r.data.read_bytes(0, &mut got);
    assert_eq!(got, data);
    assert_eq!(pair.in_flight(), 0, "SQHD reclaimed both slots");
    let _ = &mut r;
    let _ = &mut t;
}

#[test]
fn transfers_across_page_boundaries_and_with_prp_lists() {
    // Up to 513 pages (2 MiB + 4 KiB) so the PRP list chains to a second page.
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    let cases: &[(usize, usize)] = &[
        (0, 4096),       // one page: PRP1 only
        (512, 4096),     // straddles: PRP1 + PRP2 direct
        (0, 8192),       // two pages: PRP2 direct
        (1024, 8192),    // three pages: list
        (0, 512 * 4096), // 512 pages: list exactly fills one page (511 + ... no chain)
        (0, 513 * 4096), // 513 pages: chained list
        (2048, 513 * 4096),
    ];
    for (i, &(offset, len)) in cases.iter().enumerate() {
        let nlb = (len / 512) as u32;
        let mut t = transfer(&sim, offset, len);
        let data = pattern(len, i as u8);
        t.data.write_bytes(offset, &data);
        let c = run_io(
            &sim,
            &mut pair,
            &write_cmd(1, 0, nlb, t.prps).with_cid(i as u16),
        );
        assert_ok(&c, i as u16);
        sim.with_device(|m, _| assert_eq!(&m.namespace(1)[..len], &data[..], "case {i} write"));

        let r = transfer(&sim, offset, len);
        assert_eq!(
            r.prps.uses_list(),
            len + offset > 8192
                || (offset != 0 && len > 8192 - offset + 4096 - 4096) && r.prps.list_bytes > 0
        );
        let c = run_io(
            &sim,
            &mut pair,
            &read_cmd(1, 0, nlb, r.prps).with_cid(100 + i as u16),
        );
        assert_ok(&c, 100 + i as u16);
        let mut got = vec![0u8; len];
        r.data.read_bytes(offset, &mut got);
        assert_eq!(got, data, "case {i} read");
    }
}

#[test]
fn multi_segment_prps_and_sgls() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    // Three physically separate pages as one 12 KiB write via a PRP list.
    let mut segs: Vec<_> = (0..3).map(|_| sim.alloc(4096, 4096)).collect();
    let data = pattern(3 * 4096, 9);
    for (i, s) in segs.iter_mut().enumerate() {
        s.write_bytes(0, &data[i * 4096..(i + 1) * 4096]);
    }
    let mut list = sim.alloc(4096, 4096);
    let prps = build_prps(
        PageSize::SHIFT_4K,
        segs.iter().map(|s| Segment::new(s.bus_addr(), 4096)),
        Some(&mut list),
    )
    .unwrap();
    assert!(prps.uses_list());
    let c = run_io(&sim, &mut pair, &write_cmd(1, 100, 24, prps).with_cid(1));
    assert_ok(&c, 1);
    sim.with_device(|m, _| assert_eq!(&m.namespace(1)[100 * 512..100 * 512 + 3 * 4096], &data[..]));

    // Read it back through an SGL with unaligned, odd-sized segments.
    let mut a = sim.alloc(8192, 4096);
    let mut b = sim.alloc(8192, 4096);
    let mut sgl_list = sim.alloc(64, 16);
    let sgl = build_sgl(
        [
            Segment::new(a.bus_addr().offset(100), 5000),
            Segment::new(b.bus_addr().offset(3), 3 * 4096 - 5000),
        ],
        Some(&mut sgl_list),
    )
    .unwrap();
    let cmd = sgl
        .apply(nvm::ReadWrite::new(1, 100, 24).read().unwrap())
        .with_cid(2);
    assert!(cmd.uses_sgl());
    let c = run_io(&sim, &mut pair, &cmd);
    assert_ok(&c, 2);
    let mut got = vec![0u8; 3 * 4096];
    a.read_bytes(100, &mut got[..5000]);
    b.read_bytes(3, &mut got[5000..]);
    assert_eq!(got, data);
    let _ = (&mut a, &mut b);
}

#[test]
fn flush_write_zeroes_and_deallocate() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    sim.with_device(|m, _| m.namespace_mut(1).fill(0xab));
    let c = run_io(&sim, &mut pair, &nvm::flush(1).with_cid(1));
    assert_ok(&c, 1);
    let c = run_io(
        &sim,
        &mut pair,
        &nvm::write_zeroes(1, 10, 4, false).unwrap().with_cid(2),
    );
    assert_ok(&c, 2);
    sim.with_device(|m, _| {
        let ns = m.namespace(1);
        assert!(ns[10 * 512..14 * 512].iter().all(|&b| b == 0));
        assert_eq!(ns[9 * 512], 0xab);
        assert_eq!(ns[14 * 512], 0xab);
    });
    // Dataset Management / deallocate two ranges. Linux always sizes the
    // buffer for 256 ranges.
    let mut ranges = sim.alloc(256 * 16, 4096);
    ranges.write_bytes(
        0,
        &DsmRange {
            cattr: 0,
            nlb: 2,
            slba: 100,
        }
        .to_bytes(),
    );
    ranges.write_bytes(
        16,
        &DsmRange {
            cattr: 0,
            nlb: 1,
            slba: 200,
        }
        .to_bytes(),
    );
    let prps = nvme::prp::prps_for_small_transfer(PageSize::SHIFT_4K, ranges.bus_addr(), 256 * 16)
        .unwrap();
    let cmd = prps
        .apply(nvm::dataset_management(1, 2, dsm_attr::AD).unwrap())
        .with_cid(3);
    let c = run_io(&sim, &mut pair, &cmd);
    assert_ok(&c, 3);
    sim.with_device(|m, _| {
        let ns = m.namespace(1);
        assert!(ns[100 * 512..102 * 512].iter().all(|&b| b == 0));
        assert!(ns[200 * 512..201 * 512].iter().all(|&b| b == 0));
        assert_eq!(ns[102 * 512], 0xab);
    });
    // Out-of-range LBA fails with a status, not a panic.
    let t = transfer(&sim, 0, 512);
    let c = run_io(&sim, &mut pair, &read_cmd(1, 8191, 2, t.prps).with_cid(4));
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].status.sc(), Status::LBA_RANGE.sc());
    assert!(c[0].status.dnr());
}

#[test]
fn queue_full_and_credit_reclamation() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, Some(4));
    assert_eq!(pair.free_slots(), 3);
    let t = transfer(&sim, 0, 512);
    // Push without ringing: nothing reaches the device.
    for cid in 0..3 {
        pair.push(&read_cmd(1, 0, 1, t.prps).with_cid(cid)).unwrap();
    }
    assert_eq!(
        pair.push(&read_cmd(1, 0, 1, t.prps).with_cid(3)),
        Err(QueueFull)
    );
    assert_eq!(
        pair.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(3)),
        Err(QueueFull)
    );
    let before = sim.with_device(|m, _| m.completions);
    sim.tick();
    assert!(!pair.has_completions(), "no doorbell, no work");
    assert_eq!(sim.with_device(|m, _| m.completions), before);
    // One doorbell write for the batch.
    sim.clear_trace();
    pair.ring_doorbell(&sim);
    pair.ring_doorbell(&sim);
    let sq_db = nvme::regs::sq_tail_doorbell(1, 0).offset;
    let trace = sim.trace();
    assert_eq!(
        sim::trace::count_writes(&trace, sq_db),
        1,
        "second ring is a no-op"
    );
    let c = drain(&sim, &mut pair);
    assert_eq!(c.iter().map(|c| c.cid).collect::<Vec<_>>(), [0, 1, 2]);
    assert_eq!(pair.in_flight(), 0);
    assert_eq!(pair.free_slots(), 3);
    // Reaping rang the CQ head doorbell exactly once, to head = 3.
    let trace = sim.trace();
    let cq_db = nvme::regs::cq_head_doorbell(1, 0).offset;
    assert_eq!(sim::trace::writes(&trace, cq_db), [(Width::W32, 3)]);
    // An empty drain does not ring.
    sim.clear_trace();
    assert!(pair.completions(&sim).next().is_none());
    assert_eq!(sim::trace::count_writes(&sim.trace(), cq_db), 0);
}

#[test]
fn phase_wraps_over_many_laps() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, Some(5));
    let t = transfer(&sim, 0, 512);
    let before = sim.with_device(|m, _| m.completions);
    let mut next_cid = 0u16;
    // Mixed batch sizes so the CQ head lands on every slot and phase flips
    // many times.
    for round in 0..200u32 {
        let n = 1 + (round % 4) as u16;
        for _ in 0..n {
            pair.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(next_cid))
                .unwrap();
            next_cid = next_cid.wrapping_add(1);
        }
        let c = drain(&sim, &mut pair);
        assert_eq!(c.len(), usize::from(n), "round {round}");
        assert!(c.iter().all(|c| c.status.is_success()));
        assert_eq!(c.last().unwrap().cid, next_cid.wrapping_sub(1));
        assert_eq!(pair.in_flight(), 0);
    }
    assert!(!pair.is_desynced());
    assert_eq!(sim.with_device(|m, _| m.completions) - before, 500);
}

#[test]
fn stale_or_foreign_completion_marks_desync() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, Some(4));
    // Forge a completion for queue 7 at the head with the right phase.
    let forged = Cqe::new(99, 7, 0, Status::SUCCESS, true, 0);
    pair.cq_mut().buffer_mut().write_bytes(0, forged.as_bytes());
    let c: Vec<_> = pair.completions(&sim).collect();
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].cid, 99);
    assert!(pair.is_desynced());
    // Wrong phase: invisible.
    let forged = Cqe::new(98, 1, 0, Status::SUCCESS, false, 0);
    pair.cq_mut()
        .buffer_mut()
        .write_bytes(16, forged.as_bytes());
    assert!(!pair.has_completions());
    pair.reset();
    assert!(!pair.is_desynced());
}

#[test]
fn interrupt_vector_tracking() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 2);
    let p1 = make_pair(&sim, &mut ctrl, 1, None);
    let mut p2 = make_pair(&sim, &mut ctrl, 2, None);
    let t = transfer(&sim, 0, 512);
    assert!(!sim.irq_asserted());
    p2.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(1))
        .unwrap();
    sim.tick();
    assert!(sim.irq_asserted());
    assert_eq!(sim.asserted_vectors(), [2]);
    assert!(!p1.has_completions());
    assert!(p2.has_completions());
    // Masking the vector hides it from the (MSI/INTx) line.
    ctrl.mask_vector(2);
    assert!(!sim.irq_asserted());
    ctrl.unmask_vector(2);
    assert!(sim.irq_asserted());
    let c: Vec<_> = p2.completions(&sim).collect();
    assert_eq!(c.len(), 1);
    assert!(!sim.irq_asserted(), "CQ head doorbell clears the vector");
    // A polled queue (no vector) never asserts.
    let geo = ctrl.geometry();
    let sq = sim.alloc(geo.sq_bytes(), 4096);
    let cq = sim.alloc(geo.cq_bytes(), 4096);
    let mut p3 = nvme::IoQueuePair::new(3, sq, cq, sim.mmio(), &geo).unwrap();
    sim.run(ctrl.create_io_queue_pair(&sim, &mut p3, None))
        .unwrap();
    assert_eq!(p3.vector(), None);
    p3.submit(&sim, &read_cmd(1, 0, 1, t.prps).with_cid(1))
        .unwrap();
    sim.tick();
    assert!(!sim.irq_asserted());
    assert!(p3.has_completions());
}

#[test]
fn stride_and_large_page_doorbells() {
    // DSTRD = 2 (16-byte doorbell stride) and a 16 KiB controller page.
    let cfg = ModelConfig {
        dstrd: 2,
        ..ModelConfig::default()
    };
    let config = nvme::Config {
        page_shift: 14,
        ..config()
    };
    let (sim, mut ctrl) = world_with(cfg, config);
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, None);
    assert_eq!(ctrl.geometry().dstrd, 2);
    // Build PRPs with the controller's page size, not 4 KiB.
    let page = ctrl.page_size();
    assert_eq!(page.bytes(), 16384);
    let len = 40 * 1024;
    let mut data = sim.alloc(len, 16384);
    let mut list = sim.alloc(16384, 16384);
    let prps =
        nvme::prp::build_contiguous_prps(page, data.bus_addr(), len, Some(&mut list)).unwrap();
    assert!(prps.uses_list());
    let bytes = pattern(len, 3);
    data.write_bytes(0, &bytes);
    sim.clear_trace();
    let c = run_io(
        &sim,
        &mut pair,
        &write_cmd(1, 0, (len / 512) as u32, prps).with_cid(5),
    );
    assert_ok(&c, 5);
    sim.with_device(|m, _| assert_eq!(&m.namespace(1)[..len], &bytes[..]));
    let trace = sim.trace();
    assert!(
        find_write(&trace, 0x1000 + 2 * 16, |v| v == 1).is_some(),
        "SQ1 tail at stride 16"
    );
    assert!(
        find_write(&trace, 0x1000 + 3 * 16, |v| v == 1).is_some(),
        "CQ1 head at stride 16"
    );
}

/// D5.7: a live queue pair moves to another context as its memory plus a
/// `Copy` state and keeps working there, across a phase wrap, with no
/// controller involvement; a state no queue can be in is refused.
#[test]
fn queue_pair_moves_between_contexts() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let mut pair = make_pair(&sim, &mut ctrl, 1, Some(4));
    let t = transfer(&sim, 0, 512);
    // Leave the pair mid-ring with one command pushed but not rung.
    for cid in 0..5u16 {
        assert_ok(
            &run_io(&sim, &mut pair, &read_cmd(1, 0, 1, t.prps).with_cid(cid)),
            cid,
        );
    }
    pair.push(&read_cmd(1, 0, 1, t.prps).with_cid(5)).unwrap();
    let state = pair.state();
    assert_eq!(
        (state.qid, state.geometry.depth, state.cq_phase),
        (1, 4, false)
    );
    assert_ne!(state.sq_rung, state.sq_tail);
    let (sq, cq) = pair.into_buffers();
    let accesses = sim.trace().len();

    // "Another context": a fresh register handle.
    let mut moved = nvme::io::IoQueuePair::from_parts(sq, cq, sim.mmio(), state).expect("restore");
    assert_eq!(sim.trace().len(), accesses, "restoring touches no register");
    assert_eq!(moved.state(), state);
    moved.ring_doorbell(&sim);
    assert_ok(&drain(&sim, &mut moved), 5);
    for cid in 6..12u16 {
        assert_ok(
            &run_io(&sim, &mut moved, &read_cmd(1, 0, 1, t.prps).with_cid(cid)),
            cid,
        );
    }

    let bad = nvme::io::PairState {
        sq_head: 1,
        sq_rung: 0,
        sq_tail: 2,
        ..moved.state()
    };
    let (sq, cq) = moved.into_buffers();
    assert!(matches!(
        nvme::io::IoQueuePair::from_parts(sq, cq, sim.mmio(), bad),
        Err(nvme::Error::Invalid(nvme::error::Invalid::QueueState))
    ));
}
