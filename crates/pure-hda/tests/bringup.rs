//! Controller bring-up against the model: attach writes nothing, the link
//! reset follows Linux's sequence and timing, CORB/RIRB are programmed
//! the way `snd_hdac_bus_init_cmd_io` programs them, codecs are detected
//! and probed, verbs go round trip, interrupts are summarised, the chip
//! stops and shuts down.

mod common;

use common::*;
use pure_hda::ctrl::{CmdMode, Config, IrqStatus};
use pure_hda::quirks::{DriverCaps, DriverType, PositionMethod};
use pure_hda::regs;
use pure_hda::wire::verb::param;
use pure_hda::{Error, Verb};
use pure_hda_model::{Fault, ModelConfig};
use pure_sim::{Access, DmaBuffer, Instant, Width};

#[test]
fn attach_reads_only() {
    let (sim, ctrl) = world(ModelConfig::default());
    let trace = sim.trace();
    assert!(
        trace.iter().all(|a| matches!(a, Access::Read { .. })),
        "Controller::new wrote: {trace:?}"
    );
    assert_eq!(ctrl.version(), (1, 0));
    assert_eq!(ctrl.stream_layout().capture_streams, 4);
    assert_eq!(ctrl.stream_layout().playback_streams, 4);
    assert!(ctrl.dma64());
    assert_eq!(ctrl.codec_mask(), 0);
    assert!(!ctrl.is_chip_init());
    assert_eq!(ctrl.cmd_mode(), CmdMode::Corb);
    assert_eq!(ctrl.config().board.driver, DriverType::Ich);
    assert_eq!(
        ctrl.position_policy().method,
        [PositionMethod::Undecided; 2]
    );
    assert!(ctrl.uses_posbuf());
}

#[test]
fn attach_rejects_bad_memory_and_gone_device() {
    let sim = pure_sim::Sim::new(
        pure_hda_model::HdaModel::new(ModelConfig::default()),
        pure_sim::BusAddr(0x1000_0000),
    );
    let cfg = Config::for_pci(QEMU_ID).unwrap();
    let small = sim.alloc(2048, 4096);
    assert!(matches!(
        pure_hda::Controller::<S>::new(sim.mmio(), small, None, cfg),
        Err(Error::Invalid(pure_hda::Invalid::BufferTooSmall {
            need: 4096,
            ..
        }))
    ));
    let rb = sim.alloc(4096, 4096);
    let pb = sim.alloc(16, 128);
    assert!(matches!(
        pure_hda::Controller::<S>::new(sim.mmio(), rb, Some(pb), cfg),
        Err(Error::Invalid(pure_hda::Invalid::BufferTooSmall {
            need: 64,
            ..
        }))
    ));
    sim.with_device(|m, _| m.vanish());
    let rb = sim.alloc(4096, 4096);
    assert!(matches!(
        pure_hda::Controller::<S>::new(sim.mmio(), rb, None, cfg),
        Err(Error::ControllerGone)
    ));
}

#[test]
fn init_chip_follows_linux_sequence() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.clear_trace();
    let t0 = sim.now();
    sim.run(ctrl.init_chip(&sim, true)).expect("init_chip");
    let elapsed = sim.now().since(t0);
    // enter reset, 500 us PLL settle, exit reset, 1 ms codec init, plus the CRST latencies.
    assert!(elapsed >= us(1500), "{elapsed:?}");
    assert!(elapsed < ms(10), "{elapsed:?}");
    assert!(ctrl.is_chip_init());
    assert_eq!(ctrl.codec_mask(), 0x1);
    let trace = sim.trace();
    // GCTL: CRST cleared then set.
    let gctl: Vec<_> = writes(&trace, regs::GCTL.offset);
    assert!(gctl.len() >= 3, "{gctl:?}");
    assert_eq!(gctl[0].1 & 1, 0, "enter reset first");
    assert_eq!(gctl[1].1 & 1, 1, "then leave reset");
    assert!(gctl.last().unwrap().1 & 0x100 != 0, "UNSOL accepted last");
    // CORB/RIRB programming in snd_hdac_bus_init_cmd_io order.
    let corbl = find_write(&trace, regs::CORBLBASE.offset, |_| true).unwrap();
    let corbsize = find_write(&trace, regs::CORBSIZE.offset, |v| v == 2).unwrap();
    let corbwp = find_write(&trace, regs::CORBWP.offset, |v| v == 0).unwrap();
    let corbrp_rst = find_write(&trace, regs::CORBRP.offset, |v| v == 0x8000).unwrap();
    let corbrp_clr = trace.iter().skip(corbrp_rst + 1).position(|a| matches!(a, Access::Write { offset, value: 0, .. } if *offset == regs::CORBRP.offset)).unwrap() + corbrp_rst + 1;
    let corbctl = find_write(&trace, regs::CORBCTL.offset, |v| v == 2).unwrap();
    let rirbwp = find_write(&trace, regs::RIRBWP.offset, |v| v == 0x8000).unwrap();
    let rintcnt = find_write(&trace, regs::RINTCNT.offset, |v| v == 1).unwrap();
    let rirbctl = find_write(&trace, regs::RIRBCTL.offset, |v| v == 3).unwrap();
    assert!(
        corbl < corbsize
            && corbsize < corbwp
            && corbwp < corbrp_rst
            && corbrp_rst < corbrp_clr
            && corbrp_clr < corbctl,
        "CORB order"
    );
    assert!(
        corbctl < rirbwp && rirbwp < rintcnt && rintcnt < rirbctl,
        "RIRB order"
    );
    // Widths as Linux: CORBWP/CORBRP 16-bit, CORBCTL 8-bit.
    assert!(matches!(
        trace[corbwp],
        Access::Write {
            width: Width::W16,
            ..
        }
    ));
    assert!(matches!(
        trace[corbrp_rst],
        Access::Write {
            width: Width::W16,
            ..
        }
    ));
    assert!(matches!(
        trace[corbctl],
        Access::Write {
            width: Width::W8,
            ..
        }
    ));
    // Interrupts: STATESTS/RIRBSTS/INTSTS cleared before INTCTL enabled.
    let intctl = find_write(&trace, regs::INTCTL.offset, |v| {
        v & 0xc000_0000 == 0xc000_0000
    })
    .unwrap();
    let statests = find_write(&trace, regs::STATESTS.offset, |v| v == 0xff).unwrap();
    assert!(statests < intctl);
    // Position buffer base without the enable bit.
    let dpl = writes(&trace, regs::DPLBASE.offset);
    assert_eq!(dpl.len(), 1);
    assert_eq!(dpl[0].1 & 1, 0);
    assert_eq!(
        dpl[0].1 & !0x7f,
        ctrl.posbuf().unwrap().bus_addr().0 & 0xffff_ffff
    );
    // Idempotent.
    sim.clear_trace();
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert_eq!(sim.trace(), Vec::new());
}

#[test]
fn probe_codecs_and_verbs() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mask = bring_up(&sim, &mut ctrl);
    assert_eq!(mask, 1);
    let vendor = sim
        .run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
        .unwrap();
    assert_eq!(vendor, 0x1af4_0099);
    // Each verb is one CORB entry, one CORBWP store, one RIRB entry.
    let fetched = sim.with_device(|m, _| m.fetched.clone());
    assert!(fetched.contains(&Verb::get_parameter(0, 0, param::VENDOR_ID).unwrap()));
    assert_eq!(ctrl.command_io().pending(0), 0);
    assert_eq!(ctrl.command_io().spurious(), 0);
    // 300 verbs wrap the CORB and RIRB several times.
    for i in 0..300u32 {
        let r = sim.run(ctrl.read_parm(&sim, 0, 0, param::REV_ID)).unwrap();
        assert_eq!(r, 0x0010_0300, "verb {i}");
    }
    assert_eq!(
        ctrl.command_io().corb_wp(),
        sim.with_device(|m, _| m.corb_rp()) as u16
    );
    assert!(
        !ctrl.polling_mode(),
        "Linux's flag stays off until a response times out"
    );
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("hda: chip initialised"))
    );
}

#[test]
fn probe_drops_absent_slot_and_resets_chip() {
    let mut cfg = ModelConfig::default();
    cfg.codecs.push(pure_hda_model::CodecDesc::qemu_duplex(2));
    let (sim, mut ctrl) = world_with(
        cfg,
        &Config {
            timeouts: fast(),
            ..Config::for_pci(QEMU_ID).unwrap()
        },
    );
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert_eq!(ctrl.codec_mask(), 0b101);
    // Codec 2 claims presence (STATESTS) but never answers.
    sim.with_device(|m, _| m.inject(Fault::CodecSilent(2)));
    sim.clear_trace();
    let mask = sim.run(ctrl.probe_codecs(&sim)).unwrap();
    assert_eq!(mask, 1, "absent slot dropped");
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Codec #2 probe error"))
    );
    // The chip was stopped and re-initialised (another CRST cycle).
    let gctl = writes(&sim.trace(), regs::GCTL.offset);
    assert!(gctl.iter().any(|(_, v)| v & 1 == 0), "{gctl:?}");
    // Probing does not fall back to single_cmd.
    assert_eq!(ctrl.cmd_mode(), CmdMode::Corb);
    // Both codecs answer afterwards (codec 0 only).
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
}

#[test]
fn irq_summary_and_unsolicited() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.handle_irq(&sim), IrqStatus::NotOurs);
    // Enable the unsolicited response on the HP pin and unplug it.
    let en = pure_hda::wire::UnsolEnable {
        enabled: true,
        tag: 5,
    };
    sim.run(ctrl.codec_write(
        &sim,
        0,
        4,
        pure_hda::wire::verb::verb::SET_UNSOLICITED_ENABLE,
        u16::from(en.payload()),
    ))
    .unwrap();
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, false));
    sim.tick();
    assert!(sim.irq_asserted(), "RIRB response interrupt");
    assert_eq!(sim.with_device(|m, _| m.asserted_vectors()), vec![0]);
    match ctrl.handle_irq(&sim) {
        IrqStatus::Handled {
            streams,
            rirb,
            rirb_overrun,
            ..
        } => {
            assert_eq!(streams, 0);
            assert!(rirb && !rirb_overrun);
        }
        other => panic!("{other:?}"),
    }
    let u = ctrl.take_unsol().expect("unsolicited queued");
    assert!(u.is_unsolicited());
    assert_eq!(u.cad(), 0);
    assert_eq!(u.unsol().tag(), 5);
    assert!(!u.unsol().presence_detect());
    assert!(ctrl.take_unsol().is_none());
    assert!(!sim.irq_asserted());
    assert_eq!(ctrl.handle_irq(&sim), IrqStatus::NotOurs);
}

#[test]
fn stop_chip_and_shutdown() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.clear_trace();
    sim.run(ctrl.stop_chip(&sim)).unwrap();
    assert!(!ctrl.is_chip_init());
    let trace = sim.trace();
    assert!(find_write(&trace, regs::INTCTL.offset, |v| v == 0).is_some());
    assert!(find_write(&trace, regs::RIRBCTL.offset, |v| v == 0).is_some());
    assert!(find_write(&trace, regs::CORBCTL.offset, |v| v == 0).is_some());
    assert!(find_write(&trace, regs::DPLBASE.offset, |v| v == 0).is_some());
    let gctl = writes(&trace, regs::GCTL.offset);
    assert!(
        gctl.iter().all(|(_, v)| v & 0x100 == 0),
        "UNSOL off: {gctl:?}"
    );
    sim.run(ctrl.shutdown(&sim)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.gctl()) & 1, 0, "link in reset");
    // And back up again.
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert_eq!(
        sim.run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
            .unwrap(),
        0x1af4_0099
    );
}

#[test]
fn skylake_config_and_separate_tags() {
    let mut cfg = Config::for_pci(PciId::new(0x8086, 0xa170)).unwrap();
    cfg.timeouts = fast();
    assert!(cfg.board.caps.contains(DriverCaps::SEPARATE_STREAM_TAG));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    assert!(ctrl.stream_layout().separate_tags);
    assert_eq!(ctrl.stream_layout().tag(4), 1);
    assert_eq!(ctrl.position_policy().method, [PositionMethod::Posbuf; 2]);
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.config().ssync_reg(), regs::SSYNC);
}

use pure_hda::PciId;

#[test]
fn immediate_command_mode() {
    let mut cfg = Config::for_pci(QEMU_ID).unwrap();
    cfg.single_cmd = Some(true);
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &cfg);
    assert_eq!(ctrl.cmd_mode(), CmdMode::Single);
    bring_up(&sim, &mut ctrl);
    sim.clear_trace();
    let v = sim
        .run(ctrl.read_parm(&sim, 0, 0, param::VENDOR_ID))
        .unwrap();
    assert_eq!(v, 0x1af4_0099);
    let trace = sim.trace();
    assert!(find_write(&trace, regs::IC.offset, |_| true).is_some());
    assert_eq!(
        count_writes(&trace, regs::CORBWP.offset),
        0,
        "no CORB traffic"
    );
    assert_eq!(
        sim.with_device(|m, _| m.immediate_cmds),
        1 + 1,
        "probe + read"
    );
    // The CORB DMA engine was never started.
    assert_eq!(sim.with_device(|m, _| m.rirb_writes), 0);
    assert!(sim.now() > Instant::ZERO);
}
