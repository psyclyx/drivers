//! Stream lifecycle against the model: prepare (reset, BDL, setup), start
//! with `SSYNC`, period interrupts and position accounting across BDL
//! wraps, the position-method decision, multi-stream start/stop, capture,
//! cleanup.

mod common;

use common::*;
use pure_hda::ctrl::IrqStatus;
use pure_hda::quirks::{DelayMethod, PositionMethod};
use pure_hda::regs::{self, SdCtl, sd};
use pure_hda::stream::{Direction, PeriodGeometry, PositionVerdict};
use pure_hda::wire::BdlEntry;
use pure_hda::{Error, Invalid, StreamFormat};
use pure_hda_model::ModelConfig;
use pure_sim::{Access, DmaBuffer, Width};

const PERIOD: u32 = 4096;

fn play_setup(sim: &S, ctrl: &mut Ctrl) -> (Strm, Dma) {
    bring_up(sim, ctrl);
    let mut s = stream(sim, ctrl, Direction::Playback, 0);
    let (buf, segs, geom) = buffer(sim, 2, PERIOD);
    let frags = sim
        .run(ctrl.prepare_stream(sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .expect("prepare");
    assert_eq!(
        frags, 3,
        "ICH bdl_pos_adj = 1 frame: 4-byte head entry + 2 periods"
    );
    (s, buf)
}

#[test]
fn prepare_programs_descriptor_like_linux() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let (s, _buf) = play_setup(&sim, &mut ctrl);
    assert_eq!(
        s.index(),
        4,
        "first playback descriptor after 4 capture ones"
    );
    assert_eq!(s.tag(), 5);
    assert_eq!(s.fifo_size(), pure_hda_model::FIFO_SIZE);
    assert!(s.is_prepared() && !s.is_running());
    assert_eq!(s.buffer_bytes(), 2 * PERIOD);
    assert_eq!(s.period_bytes(), PERIOD);
    assert_eq!(s.period_wallclk(), 1024 * 24000 / 48000 * 1000);
    let base = regs::sd_base(4);
    let trace = sim.trace();
    // SRST set then cleared.
    let srst_set = find_write(&trace, base + sd::CTL_B.offset, |v| v & 1 == 1).unwrap();
    let srst_clr = trace.iter().skip(srst_set).position(|a| matches!(a, Access::Write { offset, value, .. } if *offset == base + sd::CTL_B.offset && value & 1 == 0)).unwrap() + srst_set;
    assert!(srst_set < srst_clr);
    // Then CTL with the tag, CBL, FMT (16-bit), LVI (16-bit), BDLPL/U, interrupt enables.
    let ctl = find_write(&trace, base + sd::CTL.offset, |v| (v >> 20) & 0xf == 5).unwrap();
    let cbl = find_write(&trace, base + sd::CBL.offset, |v| {
        v == u64::from(2 * PERIOD)
    })
    .unwrap();
    let fmt = find_write(&trace, base + sd::FORMAT.offset, |v| {
        v == u64::from(FMT_48K_16_2.0)
    })
    .unwrap();
    let lvi = find_write(&trace, base + sd::LVI.offset, |v| v == 2).unwrap();
    let bdlpl = find_write(&trace, base + sd::BDLPL.offset, |v| v == s.bdl_bus_addr().0).unwrap();
    assert!(srst_clr < ctl && ctl < cbl && cbl < fmt && fmt < lvi && lvi < bdlpl);
    assert!(matches!(
        trace[fmt],
        Access::Write {
            width: Width::W16,
            ..
        }
    ));
    assert!(matches!(
        trace[lvi],
        Access::Write {
            width: Width::W16,
            ..
        }
    ));
    let int_en = trace.iter().skip(bdlpl).position(|a| matches!(a, Access::Write { offset, value, .. } if *offset == base + sd::CTL_B.offset && value & 0x1c == 0x1c)).unwrap();
    assert!(int_en > 0);
    // Position buffer enabled.
    let dpl = writes(&trace, regs::DPLBASE.offset);
    assert_eq!(dpl.last().unwrap().1 & 1, 1);
    // Not running yet.
    assert!(!sim.with_device(|m, _| m.stream_running(4)));
    // The BDL in memory: 4-byte head with IOC, 4096 with IOC, 4092 without.
    let bdl = sim.with_device(|_, bus| {
        let mut v = Vec::new();
        for i in 0..3u64 {
            let mut b = [0u8; 16];
            bus.read(s.bdl_bus_addr().offset(i * 16), &mut b);
            v.push(BdlEntry::from_le_bytes(b));
        }
        v
    });
    assert_eq!(bdl[0].len, 4);
    assert!(bdl[0].ioc);
    assert_eq!(bdl[1].len, 4096);
    assert!(bdl[1].ioc);
    assert_eq!(bdl[2].len, 4092);
    assert!(!bdl[2].ioc);
}

#[test]
fn playback_periods_positions_and_wrap() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let (mut s, buf) = play_setup(&sim, &mut ctrl);
    sim.run(pure_hda::codec::init::setup_stream(
        &sim,
        &mut ctrl,
        0,
        2,
        s.tag(),
        0,
        FMT_48K_16_2,
        false,
    ))
    .unwrap();
    sim.clear_trace();
    let _t0 = sim.now();
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    assert!(s.is_running());
    assert!(sim.with_device(|m, _| m.stream_running(4)));
    let trace = sim.trace();
    // OLD_SSYNC on ICH: set then cleared around the start.
    let ssync = writes(&trace, regs::OLD_SSYNC.offset);
    assert_eq!(
        ssync.iter().map(|(_, v)| *v).collect::<Vec<_>>(),
        vec![1 << 4, 0]
    );
    assert_eq!(count_writes(&trace, regs::SSYNC.offset), 0);
    // INTCTL SIE bit for stream 4.
    assert!(find_write(&trace, regs::INTCTL.offset, |v| v & (1 << 4) != 0).is_some());
    let wall0 = s.start_wallclk();

    // 192 kB/s: one 4 KiB period takes 21.33 ms. The first IOC (4-byte head
    // entry) fires almost at once; the second after ~21.35 ms.
    let mut completions = 0;
    let mut positions = Vec::new();
    let mut verdicts = Vec::new();
    for _ in 0..60 {
        sim.advance(ms(1));
        if !sim.irq_asserted() {
            continue;
        }
        match ctrl.handle_irq(&sim) {
            IrqStatus::Handled { streams, .. } if streams & (1 << 4) != 0 => {
                let irq = s.ack_irq();
                assert!(!irq.is_error());
                if irq.completed {
                    completions += 1;
                    let v = s.position_ok(
                        ctrl.wallclk(),
                        ctrl.posbuf(),
                        true,
                        ctrl.bdl_pos_adj_active(),
                    );
                    verdicts.push(v);
                    let (pos, _) = s.position(ctrl.posbuf());
                    positions.push(pos);
                }
            }
            other => panic!("{other:?}"),
        }
    }
    assert!(completions >= 2, "{completions} completions, {positions:?}");
    // The first interrupt (4 bytes in) is bogus by azx_position_ok: too early.
    assert_eq!(verdicts[0], PositionVerdict::TooEarly, "{verdicts:?}");
    assert!(verdicts.contains(&PositionVerdict::Ok), "{verdicts:?}");
    // Positions are within the buffer and advance.
    assert!(positions.iter().all(|p| *p < 2 * PERIOD), "{positions:?}");
    // Position method decided: the position buffer works on this model.
    assert_eq!(s.info().position, PositionMethod::Posbuf);
    assert_eq!(
        s.info().delay,
        DelayMethod::FromLpib,
        "COUNT_LPIB_DELAY not set on ICH; decided at first period"
    );
    assert!(s.start_wallclk() > wall0);
    // The model consumed the sine wave from the buffer in order, wrapping.
    let played = sim.with_device(|m, _| m.played(4).to_vec());
    assert!(
        played.len() > 2 * PERIOD as usize,
        "{} bytes played in 60 ms",
        played.len()
    );
    let mut expected = Vec::new();
    while expected.len() < played.len() {
        let mut b = vec![0u8; 2 * PERIOD as usize];
        buf.read_bytes(0, &mut b);
        expected.extend_from_slice(&b);
    }
    assert_eq!(
        &played[..],
        &expected[..played.len()],
        "wrapped playback matches the buffer"
    );
    // LPIB and position buffer agree with the model.
    let lpib = s.lpib();
    assert!(lpib < 2 * PERIOD);
    assert_eq!(s.posbuf_position(ctrl.posbuf().unwrap()), lpib);
    // Stop: RUN cleared, SSYNC toggled, no FIFOE/DESE.
    sim.clear_trace();
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s])).unwrap();
    assert!(!s.is_running());
    assert!(!s.ctl().is_set(SdCtl::RUN));
    assert!(!sim.with_device(|m, _| m.stream_running(4)));
    let irq = s.ack_irq();
    assert!(!irq.fifo_error && !irq.desc_error);
    s.cleanup();
    assert_eq!(s.ctl().0 & 0x00ff_ffff, 0);
}

#[test]
fn two_streams_start_and_stop_together() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut a = stream(&sim, &ctrl, Direction::Playback, 0);
    let mut b = stream(&sim, &ctrl, Direction::Playback, 1);
    assert_eq!((a.index(), b.index()), (4, 5));
    let (_ba, segs_a, geom) = buffer(&sim, 2, PERIOD);
    let (_bb, segs_b, _) = buffer(&sim, 2, PERIOD);
    sim.run(ctrl.prepare_stream(&sim, &mut a, &segs_a, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.run(ctrl.prepare_stream(&sim, &mut b, &segs_b, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.clear_trace();
    sim.run(ctrl.start_streams(&sim, &mut [&mut a, &mut b]))
        .unwrap();
    let ssync = writes(&sim.trace(), regs::OLD_SSYNC.offset);
    assert_eq!(
        ssync.iter().map(|(_, v)| *v).collect::<Vec<_>>(),
        vec![0x30, 0]
    );
    assert_eq!(
        a.start_wallclk(),
        b.start_wallclk(),
        "one WALLCLK read for the group"
    );
    sim.advance(ms(30));
    let (pa, _) = a.position(ctrl.posbuf());
    let (pb, _) = b.position(ctrl.posbuf());
    assert!(pa > 0 && pb > 0);
    assert!(pa.abs_diff(pb) <= 4, "{pa} vs {pb}: synchronised start");
    sim.run(ctrl.stop_streams(&sim, &mut [&mut a, &mut b]))
        .unwrap();
    assert!(!a.is_running() && !b.is_running());
    assert!(!sim.with_device(|m, _| m.stream_running(4) || m.stream_running(5)));
}

#[test]
fn capture_stream_fills_the_buffer() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut s = stream(&sim, &ctrl, Direction::Capture, 0);
    assert_eq!(s.index(), 0);
    assert_eq!(s.tag(), 1);
    let (buf, segs, geom) = buffer(&sim, 2, PERIOD);
    // Zero the buffer so we can see the capture data land.
    sim.with_bus(|bus| bus.write(buf.bus_addr(), &vec![0u8; 2 * PERIOD as usize]));
    sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.run(pure_hda::codec::init::setup_stream(
        &sim,
        &mut ctrl,
        0,
        5,
        s.tag(),
        0,
        FMT_48K_16_2,
        false,
    ))
    .unwrap();
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    sim.advance(ms(25));
    let (pos, _delay) = s.position(ctrl.posbuf());
    assert!(pos > PERIOD, "{pos} bytes captured after 25 ms");
    let mut head = [0u8; 16];
    buf.read_bytes(0, &mut head);
    assert!(
        head.iter().any(|b| *b != 0),
        "capture data written: {head:?}"
    );
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s])).unwrap();
}

#[test]
fn geometry_and_format_rejections() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut s = stream(&sim, &ctrl, Direction::Playback, 0);
    let (_buf, segs, _) = buffer(&sim, 2, PERIOD);
    let bad = PeriodGeometry {
        buffer_bytes: 2 * PERIOD,
        period_bytes: 3000,
    };
    assert!(matches!(
        sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, bad, FMT_48K_16_2, false)),
        Err(Error::Invalid(Invalid::PeriodGeometry { .. }))
    ));
    let geom = PeriodGeometry {
        buffer_bytes: 2 * PERIOD,
        period_bytes: PERIOD,
    };
    assert!(matches!(
        sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, StreamFormat(0x70), false)),
        Err(Error::Invalid(Invalid::Format))
    ));
    // setup before set_params
    let mut fresh = stream(&sim, &ctrl, Direction::Playback, 1);
    assert!(matches!(
        sim.run(ctrl.setup_stream(&sim, &mut fresh)),
        Err(Error::Invalid(Invalid::PeriodGeometry { .. }))
    ));
    assert!(matches!(
        ctrl.stream_info(9),
        Err(Error::Invalid(Invalid::StreamIndex(9)))
    ));
    assert_eq!(ctrl.stream_index(Direction::Capture, 4), None);
}

#[test]
fn lpib_position_fix_skips_the_position_buffer() {
    let mut cfg = pure_hda::Config::for_pci(QEMU_ID).unwrap();
    cfg.position_fix = Some(pure_hda::PositionFix::Lpib);
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    assert!(!ctrl.uses_posbuf());
    bring_up(&sim, &mut ctrl);
    assert_eq!(
        count_writes(&sim.trace(), regs::DPLBASE.offset),
        0,
        "no position buffer programmed"
    );
    let mut s = stream(&sim, &ctrl, Direction::Playback, 0);
    assert_eq!(s.info().position, PositionMethod::Lpib);
    let (_buf, segs, geom) = buffer(&sim, 2, PERIOD);
    sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    sim.advance(ms(10));
    let (pos, delay) = s.position(ctrl.posbuf());
    assert_eq!(pos, s.lpib());
    assert_eq!(delay, 0);
    assert!(pos > 0);
}
