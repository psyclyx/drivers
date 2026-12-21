//! Block reads and writes against the model: ADMA2 scatter lists, SDMA
//! with boundary restarts, CMD23 / Auto CMD23 / CMD12, eMMC, the sync data
//! path driven by hand, and the post-write busy wait.

mod common;

use common::*;
use sdhci::card::{self, io::SECTOR};
use sdhci::wire::Direction;
use sdhci::{Error, Invalid, Poll, Segment};
use sdhci_model::{CardConfig, ModelConfig, cap};
use sim::DmaBuffer;

fn seg(buf: &impl DmaBuffer) -> [Segment; 1] {
    [Segment::new(buf.bus_addr(), buf.len() as u32)]
}

#[test]
fn sd_single_and_multi_block_round_trip_with_auto_cmd23() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    assert!(ctrl.info().auto_cmd23);
    let mut w = alloc(&sim, 16 * 512);
    let want = fill(&mut w, 1);
    sim.run(card::io::write(&mut ctrl, &sim, &c, 64, 16, &seg(&w)))
        .expect("write");
    assert_eq!(card_bytes(&sim, 64, 16), want);
    let r = alloc(&sim, 16 * 512);
    let done = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 64, 16, &seg(&r)))
        .expect("read");
    assert_eq!(done.bytes_xfered, 16 * 512);
    assert_eq!(read_all(&r), want);
    let one = alloc(&sim, 512);
    sim.run(card::io::read(&mut ctrl, &sim, &c, 65, 1, &seg(&one)))
        .expect("read one");
    assert_eq!(read_all(&one), want[512..1024]);
    let st = sim.with_device(|d, _| d.stats());
    assert_eq!(st.auto_cmd23, 2);
    assert_eq!(st.auto_cmd12, 0);
    // The ARGUMENT2 register carried the block count.
    let t = sim.trace();
    assert!(find_write(&t, 0x00, |v| v == 16).is_some());
}

#[test]
fn adma_scatter_list_lands_in_order() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let mut a = alloc(&sim, 1536);
    let mut b = alloc(&sim, 512);
    let mut d = alloc(&sim, 2048);
    let mut want = fill(&mut a, 3);
    want.extend(fill(&mut b, 4));
    want.extend(fill(&mut d, 5));
    let segs = [
        Segment::new(a.bus_addr(), 1536),
        Segment::new(b.bus_addr(), 512),
        Segment::new(d.bus_addr(), 2048),
    ];
    sim.run(card::io::write(&mut ctrl, &sim, &c, 0, 8, &segs))
        .expect("write");
    assert_eq!(card_bytes(&sim, 0, 8), want);
    assert!(sim.with_device(|dev, _| dev.stats().adma_descs) >= 3);
}

#[test]
fn sdma_restarts_at_each_boundary() {
    // A v3 host without 64-bit support and no ADMA table: SDMA only.
    let model = ModelConfig {
        caps: ModelConfig::default().caps & !cap::BIT64,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_sdma(model, config());
    assert!(ctrl.info().use_sdma && !ctrl.info().use_adma);
    bring_up(&sim, &mut ctrl);
    let mut scr = scratch(&sim);
    let c = sim
        .run(card::sd::attach(&mut ctrl, &sim, &mut scr))
        .expect("attach");
    // The largest request (512 KiB, `max_req_size`) starting 256 KiB into a
    // 512 KiB boundary: one pause each way.
    let n: u16 = 1024;
    let len = usize::from(n) * 512;
    let half = 256 * 1024;
    let mut w = sim.alloc(2 * len, 512 * 1024);
    let all = fill(&mut w, 9);
    let want = all[half..half + len].to_vec();
    let ws = [Segment::new(w.bus_addr().offset(half as u64), len as u32)];
    sim.run(card::io::write(&mut ctrl, &sim, &c, 1000, n, &ws))
        .expect("write");
    assert_eq!(card_bytes(&sim, 1000, usize::from(n)), want);
    let r = sim.alloc(2 * len, 512 * 1024);
    let rs = [Segment::new(r.bus_addr().offset(half as u64), len as u32)];
    sim.run(card::io::read(&mut ctrl, &sim, &c, 1000, n, &rs))
        .expect("read");
    assert_eq!(read_all(&r)[half..half + len], want[..]);
    assert_eq!(sim.with_device(|d, _| d.stats().sdma_pauses), 2);
}

#[test]
fn v1_card_without_cmd23_gets_cmd12() {
    let (sim, mut ctrl, c) = sd_ready(with_card(CardConfig::sdsc_v1(4096)));
    assert!(!c.can_cmd23(true));
    let mut w = alloc(&sim, 4 * 512);
    let want = fill(&mut w, 11);
    sim.run(card::io::write(&mut ctrl, &sim, &c, 8, 4, &seg(&w)))
        .expect("write");
    assert_eq!(card_bytes(&sim, 8, 4), want);
    // No Auto CMD12 on this host (no MULTIBLOCK_READ_ACMD12 quirk): the
    // driver sends CMD12 itself.
    assert_eq!(sim.with_device(|d, _| d.card().unwrap().seen[12]), 1);
    // Byte addressing: CMD25's argument is 8 * 512.
    let t = sim.trace();
    assert!(find_write(&t, 0x08, |v| v == 8 * 512).is_some());
}

#[test]
fn emmc_round_trip_eight_bit() {
    let (sim, mut ctrl, c) = emmc_ready(with_card(CardConfig::mmc(1 << 15)));
    let mut w = alloc(&sim, 32 * 512);
    let want = fill(&mut w, 21);
    sim.run(card::io::write(&mut ctrl, &sim, &c, 4000, 32, &seg(&w)))
        .expect("write");
    let r = alloc(&sim, 32 * 512);
    sim.run(card::io::read(&mut ctrl, &sim, &c, 4000, 32, &seg(&r)))
        .expect("read");
    assert_eq!(read_all(&r), want);
    sim.run(card::mmc::flush_cache(&mut ctrl, &sim, &c))
        .expect("flush");
}

#[test]
fn sync_data_path_issue_and_poll() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 8 * 512);
    sim.with_device(|d, _| {
        let s = d.card_mut().unwrap().storage_mut();
        for (i, b) in s[512 * 40..512 * 48].iter_mut().enumerate() {
            *b = i as u8;
        }
    });
    let segs = seg(&r);
    let req = card::io::rw_request(&ctrl, &c, Direction::Read, 40, 8, &segs).expect("request");
    ctrl.issue(&sim, &req).expect("issue");
    assert!(ctrl.in_flight());
    assert!(matches!(
        ctrl.issue(&sim, &req),
        Err(Error::Invalid(Invalid::Busy))
    ));
    let mut polls = 0;
    let done = loop {
        sim.tick();
        polls += 1;
        if let Poll::Done(c) = ctrl.poll(&sim).expect("poll") {
            break c;
        }
        assert!(polls < 10);
    };
    assert!(done.is_ok());
    assert_eq!(done.bytes_xfered, 8 * 512);
    let got = read_all(&r);
    assert!(got.iter().enumerate().all(|(i, b)| *b == i as u8));
    assert!(!ctrl.in_flight());
    assert_eq!(ctrl.poll(&sim), Ok(Poll::Idle));
}

#[test]
fn interrupt_line_follows_signal_enable() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 512);
    let segs = seg(&r);
    let req = card::io::rw_request(&ctrl, &c, Direction::Read, 0, 1, &segs).unwrap();
    assert!(!sim.irq_asserted());
    ctrl.issue(&sim, &req).unwrap();
    sim.tick();
    assert!(sim.irq_asserted());
    while let Poll::Pending = ctrl.poll(&sim).unwrap() {
        sim.tick();
    }
    assert!(!sim.irq_asserted());
}

#[test]
fn out_of_range_and_bad_geometry_are_rejected_before_the_bus() {
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let r = alloc(&sim, 1024);
    let before = sim.with_device(|d, _| d.stats().commands);
    let e = sim
        .run(card::io::read(
            &mut ctrl,
            &sim,
            &c,
            c.sectors - 1,
            2,
            &seg(&r),
        ))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::Address));
    let e = sim
        .run(card::io::read(&mut ctrl, &sim, &c, 0, 1, &seg(&r)))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::SegmentsMismatch { .. })
    ));
    assert_eq!(sim.with_device(|d, _| d.stats().commands), before);
    assert_eq!(SECTOR, 512);
}

#[test]
fn busy_detect_polls_until_programming_ends() {
    let card = CardConfig {
        prg_polls_after_write: 3,
        write_busy: ms(2),
        ..CardConfig::sdhc(1 << 16)
    };
    let (sim, mut ctrl, c) = sd_ready(with_card(card));
    let before = sim.with_device(|d, _| d.card().unwrap().seen[13]);
    let w = alloc(&sim, 512);
    let t0 = sim.now();
    sim.run(card::io::write(&mut ctrl, &sim, &c, 0, 1, &seg(&w)))
        .expect("write");
    assert!(sim.now().since(t0) >= ms(2));
    assert_eq!(
        sim.with_device(|d, _| d.card().unwrap().seen[13]) - before,
        4
    );
}

#[test]
fn stuck_programming_times_out_as_card_ready() {
    let card = CardConfig {
        prg_polls_after_write: u32::MAX,
        ..CardConfig::sdhc(1 << 16)
    };
    let (sim, mut ctrl, c) = sd_ready(with_card(card));
    let w = alloc(&sim, 512);
    let e = sim
        .run(card::io::write(&mut ctrl, &sim, &c, 0, 1, &seg(&w)))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: sdhci::Wait::CardReady,
            ..
        }
    ));
}

#[test]
fn irq_handle_acks_card_detect_with_no_request_in_flight() {
    let (sim, mut ctrl, _c) = sd_ready(ModelConfig::default());
    let irq = ctrl.irq_handle();
    assert!(irq.take_irq().is_none());
    // The card leaves while the slot is idle: the line must still drop
    // after one take_irq (a level-triggered storm otherwise).
    sim.with_device(|d, _| d.remove_card());
    assert!(sim.irq_asserted());
    let i = irq.take_irq();
    assert!(i.card_changed() && !i.gone && i.unexpected() == 0);
    assert!(!sim.irq_asserted());
    // The controller applies it: re-armed for insertion, event noted.
    assert_eq!(ctrl.on_irq(&sim, i), Ok(Poll::Idle));
    assert!(ctrl.take_card_event());
    assert_eq!(ctrl.ier() & sdhci::regs::IntStatus::CARD_DETECT, 1 << 6);
    sim.with_device(|d, _| d.insert_card(CardConfig::sdhc(1 << 16)));
    let i = irq.take_irq();
    assert!(i.card_changed());
    assert_eq!(ctrl.on_irq(&sim, i), Ok(Poll::Idle));
    assert!(ctrl.card_present());
    assert_eq!(ctrl.ier() & sdhci::regs::IntStatus::CARD_DETECT, 1 << 7);
}

#[test]
fn removal_irq_survives_level_change_before_delivery() {
    // A standalone CMD23 completion must not issue CMD18 against a new
    // medium. A combined CMD18 + data completion must not report success.
    for manual in [true, false] {
        let mut cfg = config();
        if manual {
            cfg.board.quirks2 |= sdhci::Quirks2::ACMD23_BROKEN;
        }
        let (s, mut c) = world_with(ModelConfig::default(), cfg);
        bring_up(&s, &mut c);
        let card = s
            .run(card::sd::attach(&mut c, &s, &mut scratch(&s)))
            .unwrap();
        let handle = c.irq_handle();
        let buffer = alloc(&s, 1024);
        let segments = seg(&buffer);
        let req = card::io::rw_request(&c, &card, Direction::Read, 0, 2, &segments).unwrap();
        assert_eq!(req.sbc, Some(2));
        c.issue(&s, &req).unwrap();
        s.tick();
        s.with_device(|m, _| m.remove_card());
        let irq = handle.take_irq();
        assert!(irq.card_changed());
        assert_eq!(irq.status & 3, if manual { 1 } else { 3 });
        let commands = s.with_device(|m, _| m.stats().commands);
        s.with_device(|m, _| m.insert_card(CardConfig::sdhc(1 << 16)));
        assert!(c.card_present());
        let Poll::Done(done) = c.on_irq(&s, irq).unwrap() else {
            panic!("lost removal")
        };
        assert!(done.removed && done.needs_reset);
        assert_eq!(done.error(), Some(sdhci::Fault::NoCard.into()));
        assert_eq!(done.bytes_xfered, 0);
        assert!(c.take_card_event());
        assert_eq!(c.ier() & sdhci::regs::IntStatus::CARD_DETECT, 1 << 7);
        assert_eq!(c.poll(&s), Ok(Poll::Idle));
        assert_eq!(commands, s.with_device(|m, _| m.stats().commands));
        s.run(c.reinit(&s)).unwrap();
        assert_eq!(c.ios().power_mode, sdhci::PowerMode::Off);
        let next = s
            .run(card::sd::attach(&mut c, &s, &mut scratch(&s)))
            .unwrap();
        s.run(card::io::read(&mut c, &s, &next, 0, 2, &segments))
            .unwrap();
    }
}

#[test]
fn irq_handle_runs_beside_a_request() {
    // The interrupt context needs only the handle: issue, take the
    // interrupt from the handle, apply it on the controller.
    let (sim, mut ctrl, c) = sd_ready(ModelConfig::default());
    let irq = ctrl.irq_handle();
    let r = alloc(&sim, 512);
    let segs = seg(&r);
    let req = card::io::rw_request(&ctrl, &c, Direction::Read, 0, 1, &segs).unwrap();
    ctrl.issue(&sim, &req).unwrap();
    let done = loop {
        sim.tick();
        let i = irq.take_irq();
        if let Poll::Done(d) = ctrl.on_irq(&sim, i).unwrap() {
            break d;
        }
    };
    assert!(done.is_ok());
    assert!(!sim.irq_asserted());
}

#[test]
fn a_vanished_controller_is_gone_from_the_irq_path() {
    let (sim, mut ctrl, _c) = sd_ready(ModelConfig::default());
    let irq = ctrl.irq_handle();
    sim.with_device(|d, _| d.vanish());
    let i = irq.take_irq();
    assert!(i.gone);
    assert_eq!(ctrl.on_irq(&sim, i), Err(Error::Gone));
    assert!(ctrl.is_dead());
}
