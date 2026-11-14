//! Fault injection: the device misbehaves and the driver reports it with
//! the right error, within Linux's time bounds, taking Linux's fallbacks
//! (polling mode, single-command mode, bus reset) where Linux takes them.

mod common;

use common::*;
use pure_hda::ctrl::{CmdMode, Config, IrqStatus};
use pure_hda::error::Wait;
use pure_hda::regs;
use pure_hda::stream::Direction;
use pure_hda::wire::verb::param;
use pure_hda::{Error, Timeouts};
use pure_hda_model::{Fault, ModelConfig};
use pure_sim::Instant;

fn fast_cfg() -> Config {
    Config {
        timeouts: fast(),
        ..Config::for_pci(QEMU_ID).unwrap()
    }
}

#[test]
fn rirb_never_responds_switches_to_polling_then_single_cmd() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(matches!(r, Err(Error::NoResponse { cad: 0, .. })), "{r:?}");
    // Already in polling mode (every verb polls), so one response timeout
    // then the single_cmd switch: one `response` bound.
    let waited = sim.now().since(t0);
    assert!(waited >= fast().response, "{waited:?}");
    assert!(waited < fast().response * 3, "{waited:?}");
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
    assert!(matches!(r, Err(Error::NoResponse { .. })), "{r:?}");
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
    cfg.single_cmd = Some(false);
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(matches!(r, Err(Error::NoResponse { .. })), "{r:?}");
    assert_eq!(ctrl.cmd_mode(), CmdMode::Corb);
}

#[test]
fn bus_reset_once_when_allowed() {
    let mut cfg = fast_cfg();
    cfg.allow_bus_reset = true;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    sim.clear_trace();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(matches!(r, Err(Error::NoResponse { .. })), "{r:?}");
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
    let (sim, mut ctrl) = world_with(mc, &cfg);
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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    sim.with_device(|m, _| m.inject(Fault::RirbNeverResponds));
    let t0 = sim.now();
    let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID));
    assert!(matches!(r, Err(Error::NoResponse { .. })), "{r:?}");
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("switching to polling mode"))
    );
    assert!(ctrl.polling_mode());
    // Two response bounds: one non-polling, one polling.
    assert!(sim.now().since(t0) >= fast().response * 2);
}

#[test]
fn crst_stuck_times_out_at_linux_bound() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    sim.with_device(|m, _| m.inject(Fault::CrstStuck));
    let t0 = sim.now();
    let r = sim.run(ctrl.init_chip(&sim, true));
    // Linux ignores the enter/exit timeouts and fails on GCTL == 0.
    assert!(matches!(r, Err(Error::NotReady)), "{r:?}");
    let waited = sim.now().since(t0);
    assert!(waited >= fast().link_reset, "{waited:?}");
    assert!(!ctrl.is_chip_init());
    // Linux's number for the real thing:
    assert_eq!(Timeouts::LINUX.link_reset, ms(100));
}

#[test]
fn corbrp_reset_stuck_is_logged_not_fatal() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    sim.with_device(|m, _| m.inject(Fault::CorbRpResetStuck));
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("CORB reset timeout#1"))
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
        ..Config::for_pci(pure_hda::PciId::new(0x10de, 0x0be3)).unwrap()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &nv);
    sim.with_device(|m, _| m.inject(Fault::CorbRpResetStuck));
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert!(
        !sim.logs()
            .iter()
            .any(|(_, l)| l.contains("CORB reset timeout"))
    );
}

#[test]
fn no_codecs_present() {
    let mut mc = ModelConfig::default();
    mc.codecs.clear();
    let (sim, mut ctrl) = world_with(mc, &fast_cfg());
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert_eq!(ctrl.codec_mask(), 0);
    assert!(matches!(
        sim.run(ctrl.probe_codecs(&sim)),
        Err(Error::NoCodecs)
    ));
}

#[test]
fn stream_dma_errors_are_reported() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    bring_up(&sim, &mut ctrl);
    let mut s = stream(&sim, &ctrl, Direction::Playback, 0);
    let (_buf, segs, geom) = buffer(&sim, 2, 4096);
    sim.run(ctrl.prepare_stream(&sim, &mut s, &segs, geom, FMT_48K_16_2, false))
        .unwrap();
    sim.with_device(|m, _| m.inject(Fault::StreamFifoe(4)));
    sim.run(ctrl.start_streams(&sim, &mut [&mut s])).unwrap();
    sim.advance(ms(2));
    assert!(sim.irq_asserted());
    assert!(
        matches!(ctrl.handle_irq(&sim), IrqStatus::Handled { streams, .. } if streams & (1 << 4) != 0)
    );
    let irq = s.ack_irq();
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
        !sim.logs()
            .iter()
            .any(|(_, l)| l.contains("did not enter reset"))
    );
}

#[test]
fn position_stuck_is_too_early_forever() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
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
    assert_eq!(v, pure_hda::stream::PositionVerdict::Ok);
    assert_eq!(s.info().position, pure_hda::quirks::PositionMethod::Lpib);
    assert_eq!(s.position(ctrl.posbuf()).0, 0);
    // RUN still clears on stop: no stream reset needed.
    sim.clear_trace();
    sim.run(ctrl.stop_streams(&sim, &mut [&mut s])).unwrap();
    assert!(!sim.logs().iter().any(|(_, l)| l.contains("did not")));
}

#[test]
fn unsolicited_storm_is_bounded() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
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
    let st = ctrl.handle_irq(&sim);
    assert!(
        matches!(st, IrqStatus::Handled { rirb: true, .. }),
        "{st:?}"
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
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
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
        pure_hda::wire::verb::verb::SET_UNSOLICITED_ENABLE,
        0x80,
    ))
    .unwrap();
    sim.with_device(|m, _| m.inject(Fault::RirbOverrun));
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, true));
    match ctrl.handle_irq(&sim) {
        IrqStatus::Handled { rirb_overrun, .. } => assert!(rirb_overrun),
        other => panic!("{other:?}"),
    }
}

use pure_hw::Mmio;

#[test]
fn vanished_device() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID)),
        Err(Error::ControllerGone)
    ));
    assert_eq!(ctrl.handle_irq(&sim), IrqStatus::Gone);
    assert!(matches!(
        sim.run(ctrl.stop_chip(&sim)),
        Err(Error::ControllerGone)
    ));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    sim.with_device(|m, _| m.vanish());
    assert!(matches!(
        sim.run(ctrl.init_chip(&sim, true)),
        Err(Error::ControllerGone)
    ));
}

#[test]
fn power_state_timeout_names_the_node() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &fast_cfg());
    bring_up(&sim, &mut ctrl);
    let _c = probe_codec(&sim, &mut ctrl, 0);
    // The model's nodes follow power requests at once; a node without
    // power control (the pin) reports D0 regardless, so asking it for D3
    // never "arrives".
    let t0 = sim.now();
    let r = sim.run(pure_hda::codec::init::sync_power_state(
        &sim,
        &mut ctrl,
        0,
        4,
        pure_hda::wire::PowerState::D3,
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
    assert!(sim.now().since(t0) >= fast().power_state);
    assert!(sim.now() > Instant::ZERO);
}
