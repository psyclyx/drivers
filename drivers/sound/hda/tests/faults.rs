//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within Linux's time bounds, taking Linux's fallbacks
//! (polling mode, single-command mode, bus reset) where Linux takes them.

mod common;

use common::*;
use hda::ctrl::{CmdMode, Config, Escalation, Irq, Recovery, RirbWork, SingleCmd};
use hda::error::Wait;
use hda::regs;
use hda::stream::Direction;
use hda::wire::verb::param;
use hda::{Error, Fault as HdaFault, PciId, Timeouts};
use hda_model::{Fault, ModelConfig};
use hw::pci::PciKey;
use sim::Instant;

fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..qemu_config()
    }
}

#[test]
fn rirb_never_responds_switches_to_polling_then_single_cmd() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(
        matches!(
            r,
            Err(Error::Device(HdaFault::NoResponse {
                cad: 0,
                escalation: Escalation::SingleCmd,
                ..
            }))
        ),
        "{r:?}"
    );
    // Already in polling mode (every verb polls), so one response timeout
    // then the single_cmd switch: one `response` bound.
    let waited = sim.now().since(t0);
    assert!(waited >= fast().response.limit, "{waited:?}");
    assert!(waited < fast().response.limit * 3, "{waited:?}");
    assert_eq!(ctrl.cmd_mode(), CmdMode::Single);
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("switching to single_cmd mode"))
    );
    // The rings were stopped.
    assert!(find_write(&sim.trace(), regs::CORBCTL.offset, |v| v == 0).is_some());
    assert_eq!(ctrl.command_io().pending(0), 0, "response counter reset");
    // Still faulted: the immediate interface times out too, fast (50 us).
    let t1 = sim.now();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(
        matches!(r, Err(Error::Device(HdaFault::NoResponse { .. }))),
        "{r:?}"
    );
    assert!(sim.now().since(t1) < ms(1));
    // Fault cleared: single_cmd works.
    sim.with_device(|m, _| m.clear_faults());
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
    assert_eq!(
        ctrl.cmd_mode(),
        CmdMode::Single,
        "Linux never switches back"
    );
}

#[test]
fn no_single_cmd_fallback_when_forbidden() {
    let mut cfg = fast_cfg();
    cfg.verb_recovery.single_cmd = SingleCmd::Never;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(
        matches!(r, Err(Error::Device(HdaFault::NoResponse { .. }))),
        "{r:?}"
    );
    assert_eq!(ctrl.cmd_mode(), CmdMode::Corb);
}

#[test]
fn bus_reset_once_when_allowed() {
    let mut cfg = fast_cfg();
    cfg.verb_recovery.bus_reset = true;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    sim.clear_trace();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(
        matches!(r, Err(Error::Device(HdaFault::NoResponse { .. }))),
        "{r:?}"
    );
    assert!(sim.logs().iter().any(|(_, l)| l.contains("resetting bus")));
    // A full link reset happened in between (CRST cleared), then single_cmd.
    let gctl = writes(&sim.trace(), regs::GCTL.offset);
    assert!(gctl.iter().any(|(_, v)| v & 1 == 0), "{gctl:?}");
    assert_eq!(ctrl.cmd_mode(), CmdMode::Single);
    assert!(ctrl.is_chip_init());
}

#[test]
fn slow_responses_within_the_bound_keep_polling_off() {
    let mut cfg = fast_cfg();
    cfg.polling_mode = false;
    let mc = ModelConfig {
        response_latency: ms(5),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world_with(mc, cfg);
    bring_up(&sim, &mut ctrl);
    assert!(
        !ctrl.polling_mode(),
        "responses came within the bound: no flip"
    );
    // Slow responses are fine within the bound.
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
}

#[test]
fn polling_flip_is_logged_on_first_timeout() {
    let mut cfg = fast_cfg();
    cfg.polling_mode = false;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(
        matches!(r, Err(Error::Device(HdaFault::NoResponse { .. }))),
        "{r:?}"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("switching to polling mode"))
    );
    assert!(ctrl.polling_mode());
    // Two response bounds: one non-polling, one polling.
    assert!(sim.now().since(t0) >= fast().response.limit * 2);
}

#[test]
fn crst_stuck_times_out_at_linux_bound() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    sim.with_device(|m, _| m.inject(Fault::CrstStuck));
    let t0 = sim.now();
    let r = sim.run(ctrl.init_chip(&sim, true));
    // Linux ignores the enter/exit timeouts and fails on GCTL == 0.
    assert!(matches!(r, Err(Error::Device(HdaFault::NotReady))), "{r:?}");
    let waited = sim.now().since(t0);
    assert!(waited >= fast().link_reset.limit, "{waited:?}");
    assert!(!ctrl.is_chip_init());
    // Linux's number for the real thing:
    assert_eq!(Timeouts::LINUX.link_reset.limit, ms(100));
}

#[test]
fn corbrp_reset_stuck_is_logged_not_fatal() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    sim.with_device(|m, _| m.inject(Fault::CorbRpResetStuck));
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    // Linux logs "CORB reset timeout#1"; here the ignored wait is an event.
    assert!(
        sim.events()
            .iter()
            .any(|l| l.contains("ignored CorbRpResetSet")),
        "{:?}",
        sim.events()
    );
    // Linux carries on; verbs still work (the model's pointer is reset).
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
    // And NVIDIA's CORBRP_SELF_CLEAR skips the dance entirely.
    let nv = Config {
        timeouts: fast(),
        ..Config::for_pci(PciKey::new(PciId::new(0x10de, 0x0be3))).unwrap()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), nv);
    sim.with_device(|m, _| m.inject(Fault::CorbRpResetStuck));
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert!(!sim.events().iter().any(|l| l.contains("CorbRp")));
}

#[test]
fn no_codecs_present() {
    let mut mc = ModelConfig::default();
    mc.codecs.clear();
    let (sim, mut ctrl) = world_with(mc, fast_cfg());
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert_eq!(ctrl.codec_mask(), 0);
    assert!(matches!(
        sim.run(ctrl.detect_codecs(&sim)),
        Err(Error::Device(HdaFault::NoCodecs))
    ));
}

#[test]
fn stream_dma_errors_are_reported() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    let mut s = stream(&sim, &ctrl, Direction::Playback, 0);
    let (_buf, segs, geom) = buffer(&sim, 2, 4096);
    sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.with_device(|m, _| m.inject(Fault::StreamFifoe(4)));
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    sim.advance(ms(2));
    assert!(sim.irq_asserted());
    let taken = ctrl.take_irq();
    assert!(taken.stream(4), "{taken:?}");
    let irq = s.on_irq(taken).expect("stream 4's bit");
    assert!(irq.fifo_error && !irq.desc_error);
    assert!(
        sim.with_device(|m, _| m.stream_running(4)),
        "FIFOE does not stop the engine"
    );
    sim.with_device(|m, _| m.inject(Fault::StreamDese(4)));
    sim.advance(ms(2));
    let irq = s.ack_irq();
    assert!(irq.desc_error);
    assert!(
        !sim.with_device(|m, _| m.stream_running(4)),
        "DESE stops the engine"
    );
    // The driver's stop still completes (RUN already clear) without a reset.
    sim.clear_trace();
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s])).unwrap();
    assert!(
        !sim.events()
            .iter()
            .any(|l| l.contains("ignored StreamReset")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn position_stuck_is_too_early_forever() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    let mut s = stream(&sim, &ctrl, Direction::Playback, 0);
    let (_buf, segs, geom) = buffer(&sim, 2, 4096);
    sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.with_device(|m, _| m.inject(Fault::PositionStuck(4)));
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    sim.advance(ms(50));
    assert!(!sim.irq_asserted(), "no period interrupts");
    let (pos, _) = s.position(ctrl.posbuf());
    assert_eq!(pos, 0);
    // A caller's watchdog would see the position frozen. position_ok on a
    // synthetic interrupt finds the position buffer at 0 and falls back to
    // LPIB (Linux: "Invalid position buffer, using LPIB read method
    // instead"); the hardware half then says OK (the ALSA hw_ptr check that
    // would turn this into a retry is the caller's).
    let v = s.position_ok(ctrl.wallclk(), ctrl.posbuf(), false, true);
    assert_eq!(v, hda::stream::PositionVerdict::Ok);
    assert_eq!(s.info().position, hda::quirks::PositionMethod::Lpib);
    assert_eq!(s.position(ctrl.posbuf()).0, 0);
    // RUN still clears on stop: no stream reset needed.
    sim.clear_trace();
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s])).unwrap();
    assert!(
        !sim.events()
            .iter()
            .any(|l| l.contains("ignored StreamReset"))
    );
}

#[test]
fn unsolicited_storm_is_bounded() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.inject(Fault::UnsolStorm {
            cad: 0,
            count: 200,
            tag: 7,
        });
    });
    sim.tick();
    // 200 responses overflow the 256-entry RIRB by nothing but the 64-entry
    // unsolicited queue by a lot.
    let st = ctrl.take_irq();
    assert!(matches!(st, Irq::Ours { rirb: true, .. }), "{st:?}");
    assert!(
        ctrl.on_irq(&sim, st)
            .update()
            .is_some_and(|u| u.unsolicited == 200)
    );
    let mut n = 0;
    while ctrl.take_unsol().is_some() {
        n += 1;
    }
    assert_eq!(n, 64, "queue capacity");
    assert_eq!(ctrl.command_io().unsol().dropped(), 200 - 64);
    // Solicited verbs still work afterwards.
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
}

#[test]
fn rirb_overrun_is_reported() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbOverrun));
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
    // exec_verb's poll acknowledged RIRBSTS (including OVERRUN) itself.
    let sts: u8 = sim.mmio().read8(regs::RIRBSTS.offset);
    assert_eq!(sts & 4, 0);
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, false)); // no unsol enabled: nothing
    sim.run(ctrl.codec_write(
        &sim,
        0,
        4,
        hda::wire::verb::verb::SET_UNSOLICITED_ENABLE,
        0x80,
    ))
    .unwrap();
    sim.with_device(|m, _| m.inject(Fault::RirbOverrun));
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, true));
    match ctrl.take_irq() {
        Irq::Ours { rirb_overrun, .. } => assert!(rirb_overrun),
        other => panic!("{other:?}"),
    }
}

use hw::Mmio;

#[test]
fn vanished_device() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID)),
        Err(Error::Gone)
    ));
    assert_eq!(ctrl.take_irq(), Irq::Gone);
    assert_eq!(ctrl.irq_handle().take_irq(), Irq::Gone);
    assert!(matches!(sim.run(ctrl.stop_chip(&sim)), Err(Error::Gone)));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        sim.run(ctrl.init_chip(&sim, true)),
        Err(Error::Gone)
    ));
}

#[test]
fn power_state_timeout_names_the_node() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    let _c = probe_codec(&sim, &mut ctrl, 0);
    // The model's nodes follow power requests at once; a node without
    // power control (the pin) reports D0 regardless, so asking it for D3
    // never "arrives".
    let t0 = sim.now();
    let r = sim.run(hda::codec::init::sync_power_state(
        &sim,
        &mut ctrl,
        0,
        4,
        hda::wire::PowerState::D3,
    ));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::PowerState { cad: 0, nid: 4 },
                ..
            })
        ),
        "{r:?}"
    );
    assert!(sim.now().since(t0) >= fast().power_state.limit);
    assert!(sim.now() > Instant::ZERO);
}

#[test]
fn manual_recovery_returns_one_step_at_a_time() {
    let mut cfg = fast_cfg();
    cfg.polling_mode = false;
    cfg.verb_recovery.mode = Recovery::Manual;
    cfg.verb_recovery.bus_reset = true;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let step = |r: hda::Result<u32>| match r {
        Err(Error::Device(HdaFault::NoResponse {
            cad: 0, escalation, ..
        })) => escalation,
        other => panic!("{other:?}"),
    };

    // 1: one response bound, then polling mode; the verb is abandoned.
    let t0 = sim.now();
    let e = step(sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID)));
    assert_eq!(e, Escalation::PollingMode);
    assert!(
        sim.now().since(t0) < fast().response.limit * 2,
        "one bound only"
    );
    assert!(ctrl.polling_mode());
    assert_eq!(
        ctrl.command_io().pending(0),
        0,
        "a lost response cannot block the next verb"
    );
    sim.run(ctrl.recover(&sim, e)).unwrap();

    // 2: a bus reset is due, and it is the caller's to perform.
    sim.clear_trace();
    let e = step(sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID)));
    assert_eq!(e, Escalation::BusReset);
    let crst_low = |sim: &S| {
        writes(&sim.trace(), regs::GCTL.offset)
            .iter()
            .any(|(_, v)| v & 1 == 0)
    };
    assert!(!crst_low(&sim), "Manual: exec_verb did not reset the bus");
    sim.run(ctrl.recover(&sim, e)).unwrap();
    assert!(crst_low(&sim), "recover did");
    assert!(ctrl.is_chip_init());

    // 3: single-command mode; recover stops the CORB/RIRB engines.
    sim.clear_trace();
    let e = step(sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID)));
    assert_eq!(e, Escalation::SingleCmd);
    assert_eq!(ctrl.cmd_mode(), CmdMode::Single);
    assert!(find_write(&sim.trace(), regs::CORBCTL.offset, |v| v == 0).is_none());
    sim.run(ctrl.recover(&sim, e)).unwrap();
    assert!(find_write(&sim.trace(), regs::CORBCTL.offset, |v| v == 0).is_some());

    // The immediate interface works once the device answers again.
    sim.with_device(|m, _| m.clear_faults());
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
}

#[test]
fn verbs_through_the_sync_primitives() {
    use hda::Submit;
    use hda::wire::Verb;
    for single in [false, true] {
        let mut cfg = fast_cfg();
        if single {
            cfg.verb_recovery.single_cmd = SingleCmd::Always;
        }
        let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
        bring_up(&sim, &mut ctrl);
        let verb = Verb::get_parameter(0, 0, param::VENDOR_ID).unwrap();
        // No future: submit, then look on the embedder's own schedule.
        assert_eq!(ctrl.submit_verb(&sim, verb).unwrap(), Submit::Sent);
        let mut looks = 0;
        let r = loop {
            if let Some(r) = ctrl.poll_verb(&sim, 0).unwrap() {
                break r;
            }
            looks += 1;
            assert!(looks < 1000, "no response");
            sim.advance(us(10));
        };
        assert_eq!(r, 0x1af4_0099, "single={single}");
        assert_eq!(ctrl.command_io().last_cmd(0), verb.0);
        // A timeout's next step is a value, without a hal that waits.
        sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
        if !single {
            assert_eq!(ctrl.submit_verb(&sim, verb).unwrap(), Submit::Sent);
            if !ctrl.polling_mode() {
                assert_eq!(ctrl.escalate(&sim, 0), Escalation::PollingMode);
                assert_eq!(ctrl.command_io().pending(0), 1, "still waiting for it");
            }
            assert_eq!(ctrl.escalate(&sim, 0), Escalation::SingleCmd);
            assert_eq!(ctrl.command_io().pending(0), 0);
        }
    }
}

#[test]
fn irq_handle_acks_without_the_controller() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast_cfg());
    bring_up(&sim, &mut ctrl);
    let irq = ctrl.irq_handle();
    let mut s = stream(&sim, &ctrl, Direction::Playback, 0);
    let (_buf, segs, geom) = buffer(&sim, 2, 4096);
    sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    sim.advance(ms(30));
    assert!(sim.irq_asserted());
    let taken = irq.take_irq();
    assert!(taken.stream(s.index()), "{taken:?}");
    // The controller has nothing to consume; the stream acks its own bit.
    assert_eq!(ctrl.on_irq(&sim, taken), RirbWork::Idle);
    assert!(s.on_irq(taken).is_some_and(|st| st.completed));
    assert!(
        s.on_irq(Irq::NotOurs).is_none(),
        "another device's interrupt"
    );
    assert!(!sim.irq_asserted());
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s])).unwrap();
}

#[test]
fn denylisted_and_unknown_functions_do_not_bind() {
    let denied = PciKey::new(PciId::new(0x1022, 0x1487)).with_subsystem(PciId::new(0x1462, 0xcb60));
    assert!(Config::for_pci(denied).is_none());
    assert!(Config::for_pci(PciKey::new(PciId::new(0x1b36, 0x0010))).is_none());
}

/// The full bring-up and a played period over a register block that
/// leaves the bus after `gone_after` accesses: attach, chip init, codec
/// detection and enumeration, stream prepare/start, interrupts, stop, and
/// one more verb. The first error, if any, is returned.
fn bring_up_over_faulty(gone_after: u64) -> (u64, Result<(), Error>) {
    use hda::codec::Codec;
    use probe::fault::{Faulty, GoneAfter};
    let sim = S::new(
        hda_model::HdaModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let regs = Faulty::new(
        sim.mmio(),
        GoneAfter {
            accesses: gone_after,
        },
    );
    let run = || -> Result<(), Error> {
        let rb = sim.alloc(RB, 4096);
        let posbuf = sim.alloc(POSBUF, 128);
        let mut ctrl = hda::ctrl::Controller::new(&regs, rb, Some(posbuf), fast_cfg())?;
        sim.run(ctrl.init_chip(&sim, true))?;
        let mask = sim.run(ctrl.detect_codecs(&sim))?;
        let cad = mask.trailing_zeros() as u8;
        let _codec = sim.run(Codec::<16>::identify(&sim, &mut ctrl, cad))?;
        let idx = ctrl
            .stream_index(Direction::Playback, 0)
            .expect("stream index");
        let mut s = ctrl.stream(&regs, idx, sim.alloc(4096, 128))?;
        let (_buf, segs, geom) = buffer(&sim, 2, 4096);
        sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))?;
        sim.run(ctrl.start_streams(&sim, &mut [&mut s]))?;
        for _ in 0..12 {
            sim.advance(ms(1));
            let irq = ctrl.take_irq();
            if irq == Irq::Gone {
                return Err(Error::Gone);
            }
            let _ = ctrl.on_irq(&sim, irq);
            if s.on_irq(irq).is_some() {
                let _ = s.position(ctrl.posbuf());
            }
        }
        sim.run(ctrl.stop_streams(&sim, &mut [&mut s]))?;
        sim.run(ctrl.read_parm(&sim, cad, 0, param::VENDOR_ID))?;
        Ok(())
    };
    let r = run();
    (regs.accesses(), r)
}

/// Surprise removal at every register access of bring-up and a played
/// period: the driver reports `Gone` (never `Ok`, a timeout or a panic).
#[test]
fn gone_after_every_access_is_reported_as_gone() {
    let (total, r) = bring_up_over_faulty(u64::MAX);
    assert_eq!(r, Ok(()));
    assert!(total > 200, "{total} accesses");
    for k in 0..total {
        let (_, r) = bring_up_over_faulty(k);
        assert_eq!(
            r.map_err(|e| e.kind()),
            Err(hw::error::Kind::Gone),
            "device gone after {k} of {total} accesses"
        );
    }
}
