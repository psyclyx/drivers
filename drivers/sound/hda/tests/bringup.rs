//! Controller bring-up against the model: attach writes nothing, the link
//! reset follows Linux's sequence and timing, CORB/RIRB are programmed
//! the way `snd_hdac_bus_init_cmd_io` programs them, codecs are detected
//! and probed, verbs go round trip, interrupts are summarised, the chip
//! stops and shuts down.

mod common;

use common::*;
use hda::ctrl::{CmdMode, Config, Irq, RirbWork, SingleCmd, State};
use hda::quirks::{DriverCaps, DriverType, PositionMethod};
use hda::regs;
use hda::wire::verb::param;
use hda::{Error, Verb};
use hda_model::{Fault, ModelConfig};
use hw::pci::PciKey;
use hw::regmap::Width;
use probe::Record;
use probe::query::{count, find_from};
use sim::{DmaBuffer, Instant};

#[test]
fn attach_reads_only() {
    let (sim, ctrl) = world(ModelConfig::default());
    let trace = sim.trace();
    assert!(
        count(&trace, |r| r.io().is_some_and(probe::Io::is_write)) == 0,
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
    let sim = sim::Sim::new(
        hda_model::HdaModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let cfg = qemu_config();
    let small = sim.alloc(2048, 4096);
    assert!(matches!(
        Ctrl::new(sim.mmio(), small, None, cfg),
        Err(Error::Invalid(hda::Invalid::BufferTooSmall {
            need: 4096,
            ..
        }))
    ));
    let rb = sim.alloc(4096, 4096);
    let pb = sim.alloc(16, 128);
    assert!(matches!(
        Ctrl::new(sim.mmio(), rb, Some(pb), cfg),
        Err(Error::Invalid(hda::Invalid::BufferTooSmall {
            need: 64,
            ..
        }))
    ));
    sim.with_device(|m, _| m.vanish());
    let rb = sim.alloc(4096, 4096);
    assert!(matches!(
        Ctrl::new(sim.mmio(), rb, None, cfg),
        Err(Error::Gone)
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
    let corbrp_clr = find_from(&trace, corbrp_rst + 1, |r| {
        r.is_write_to(regs::CORBRP.offset) && r.io().is_some_and(|io| io.value == 0)
    })
    .unwrap();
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
    let width = |i: usize| match probe::AsRecord::as_record(&trace[i]) {
        Record::Mmio(io) => io.width,
        other => panic!("{other:?}"),
    };
    assert_eq!(width(corbwp), Width::W16);
    assert_eq!(width(corbrp_rst), Width::W16);
    assert_eq!(width(corbctl), Width::W8);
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
fn detect_codecs_and_verbs() {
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
            .any(|(_, l)| l.contains("chip initialised"))
    );
}

#[test]
fn probe_drops_absent_slot_and_resets_chip() {
    let mut cfg = ModelConfig::default();
    cfg.codecs.push(hda_model::CodecDesc::qemu_duplex(2));
    let (sim, mut ctrl) = world_with(
        cfg,
        Config {
            timeouts: fast(),
            ..qemu_config()
        },
    );
    sim.run(ctrl.init_chip(&sim, true)).unwrap();
    assert_eq!(ctrl.codec_mask(), 0b101);
    // Codec 2 claims presence (STATESTS) but never answers.
    sim.with_device(|m, _| m.inject(Fault::CodecSilent(2)));
    sim.clear_trace();
    let mask = sim.run(ctrl.detect_codecs(&sim)).unwrap();
    assert_eq!(mask, 1, "absent slot dropped");
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Codec #2 probe error"))
    );
    // Every lifecycle transition is an event: Ready -> Stopped -> Ready.
    assert!(sim.events().iter().any(|l| l.contains("Ready -> Stopped")));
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
    assert_eq!(ctrl.take_irq(), Irq::NotOurs);
    // Enable the unsolicited response on the HP pin and unplug it.
    let en = hda::wire::UnsolEnable {
        enabled: true,
        tag: 5,
    };
    sim.run(ctrl.codec_write(
        &sim,
        0,
        4,
        hda::wire::verb::verb::SET_UNSOLICITED_ENABLE,
        u16::from(en.payload()),
    ))
    .unwrap();
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, false));
    sim.tick();
    assert!(sim.irq_asserted(), "RIRB response interrupt");
    assert_eq!(sim.asserted_vectors(), vec![0]);
    let irq = ctrl.take_irq();
    match irq {
        Irq::Ours {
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
    // take_irq acknowledged RIRBSTS; on_irq consumes the entry.
    assert!(
        ctrl.on_irq(&sim, irq)
            .update()
            .is_some_and(|u| u.unsolicited == 1)
    );
    let u = ctrl.take_unsol().expect("unsolicited queued");
    assert!(u.is_unsolicited());
    assert_eq!(u.cad(), 0);
    assert_eq!(u.unsol().tag(), 5);
    assert!(!u.unsol().presence_detect());
    assert!(ctrl.take_unsol().is_none());
    assert!(!sim.irq_asserted());
    assert_eq!(ctrl.take_irq(), Irq::NotOurs);
}

/// Creative X-Fi (`CTX_WORKAROUND`): Linux waits 80 µs after a response
/// interrupt before reading the RIRB (`azx_interrupt`). `on_irq` leaves the
/// ring alone and says when to read it; `read_rirb` then consumes it.
#[test]
fn ctx_workaround_defers_the_rirb_read() {
    let cfg = Config::for_pci(PciKey::new(hda::PciId::new(0x1102, 0x0009))).expect("X-Fi");
    assert!(cfg.board.caps.contains(DriverCaps::CTX_WORKAROUND));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl);
    assert!(find_write(&sim.trace(), regs::RINTCNT.offset, |v| v == 0xc0).is_some());
    let en = hda::wire::UnsolEnable {
        enabled: true,
        tag: 5,
    };
    sim.run(ctrl.codec_write(
        &sim,
        0,
        4,
        hda::wire::verb::verb::SET_UNSOLICITED_ENABLE,
        u16::from(en.payload()),
    ))
    .unwrap();
    sim.with_device(|m, bus| m.plug_jack(bus, 0, 4, false));
    sim.tick();
    let irq = ctrl.take_irq();
    assert!(matches!(irq, Irq::Ours { rirb: true, .. }), "{irq:?}");
    sim.clear_trace();
    assert_eq!(ctrl.on_irq(&sim, irq), RirbWork::After(us(80)));
    assert!(sim.trace().is_empty(), "on_irq touched nothing");
    assert!(ctrl.take_unsol().is_none());
    sim.advance(us(80));
    assert!(
        ctrl.read_rirb(&sim)
            .update()
            .is_some_and(|u| u.unsolicited == 1)
    );
    assert_eq!(ctrl.take_unsol().map(|u| u.unsol().tag()), Some(5));
    // Nothing new: an empty read.
    assert_eq!(
        ctrl.read_rirb(&sim),
        RirbWork::Read(hda::cmd::RirbUpdate::default())
    );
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
    assert_eq!(ctrl.state(), State::LinkReset);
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
    let mut cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, 0xa170))).unwrap();
    cfg.timeouts = fast();
    assert!(cfg.board.caps.contains(DriverCaps::SEPARATE_STREAM_TAG));
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    assert!(ctrl.stream_layout().separate_tags);
    assert_eq!(ctrl.stream_layout().tag(4), 1);
    assert_eq!(ctrl.position_policy().method, [PositionMethod::Posbuf; 2]);
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.config().ssync_reg(), regs::SSYNC);
}

use hda::PciId;

#[test]
fn immediate_command_mode() {
    let mut cfg = qemu_config();
    cfg.verb_recovery.single_cmd = SingleCmd::Always;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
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

#[test]
fn for_pci_reads_subsystem_and_applies_denylist() {
    use hda::PciId;
    use hda::ctrl::Timeouts;
    use sim::pci::ConfigBytes;
    let for_cfg = |c: &ConfigBytes| Config::for_pci(PciKey::read_from(c));
    let pci = ConfigBytes::new()
        .with_id(QEMU_ID)
        .with_subsystem(PciId::new(0x1043, 0x1262));
    let cfg = for_cfg(&pci).expect("azx_ids binds ICH6");
    assert_eq!(cfg.pci.id, QEMU_ID);
    assert_eq!(cfg.pci.subsystem, PciId::new(0x1043, 0x1262));
    assert_eq!(
        cfg.codec_probe_mask(),
        Some(0x103),
        "the subsystem-keyed probe_mask list applies"
    );
    assert_eq!(cfg.timeouts, Timeouts::LINUX);
    assert_eq!(cfg.board, qemu_config().board);
    // driver_denylist: the AMD Starship row binds by id, but not on an
    // ASUS ROG Zenith II ("Skipping the device on the denylist").
    let amd = PciId::new(0x1022, 0x1487);
    assert!(Config::for_pci(PciKey::new(amd)).is_some());
    let denied = ConfigBytes::new()
        .with_id(amd)
        .with_subsystem(PciId::new(0x1043, 0x874f));
    assert!(for_cfg(&denied).is_none());
    let other_board = ConfigBytes::new()
        .with_id(amd)
        .with_subsystem(PciId::new(0x1043, 0x0001));
    assert!(for_cfg(&other_board).is_some());
    // Not in azx_ids at all.
    let nvme = ConfigBytes::new().with_id(PciId::new(0x1b36, 0x0010));
    assert!(for_cfg(&nvme).is_none());
}

#[test]
fn init_pci_follows_azx_init_pci() {
    use hda::PciId;
    use sim::pci::ConfigBytes;
    let pci = ConfigBytes::new().with_id(QEMU_ID);
    // ICH6: TCSEL bits 0-2 cleared, the rest kept; no snoop control.
    let (_sim, ctrl) = world(ModelConfig::default());
    pci.set8(regs::PCIREG_TCSEL, 0xf5);
    assert_eq!(ctrl.init_pci(&pci), None);
    assert_eq!(pci.get8(regs::PCIREG_TCSEL), 0xf0);
    // ATI SB450 (NO_TCSEL, ATI snoop): TCSEL untouched, snoop byte to
    // `Config::snoop` under the 0x07 mask.
    let ati = Config::for_pci(PciKey::new(PciId::new(0x1002, 0x437b))).unwrap();
    assert!(ati.snoop);
    let (_sim, ctrl) = world_with(ModelConfig::default(), ati);
    pci.set8(regs::PCIREG_TCSEL, 0x07);
    pci.set8(regs::ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR, 0xf9);
    assert_eq!(ctrl.init_pci(&pci), None);
    assert_eq!(pci.get8(regs::PCIREG_TCSEL), 0x07, "NO_TCSEL");
    assert_eq!(pci.get8(regs::ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR), 0xfa);
    let mut ati_off = ati;
    ati_off.snoop = false;
    let (_sim, ctrl) = world_with(ModelConfig::default(), ati_off);
    assert_eq!(ctrl.init_pci(&pci), None);
    assert_eq!(pci.get8(regs::ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR), 0xf8);
    // NVIDIA MCP: the three coherence bytes, under their masks.
    let nv = Config::for_pci(PciKey::new(PciId::new(0x10de, 0x0be3))).unwrap();
    let (_sim, ctrl) = world_with(ModelConfig::default(), nv);
    pci.set8(regs::NVIDIA_HDA_TRANSREG_ADDR, 0x30);
    pci.set8(regs::NVIDIA_HDA_ISTRM_COH, 0x02);
    pci.set8(regs::NVIDIA_HDA_OSTRM_COH, 0x00);
    assert_eq!(ctrl.init_pci(&pci), None);
    assert_eq!(pci.get8(regs::NVIDIA_HDA_TRANSREG_ADDR), 0x3f);
    assert_eq!(pci.get8(regs::NVIDIA_HDA_ISTRM_COH), 0x03);
    assert_eq!(pci.get8(regs::NVIDIA_HDA_OSTRM_COH), 0x01);
    // Skylake (SCH snoop): DEVC.NOSNOOP ends up `!snoop`; the word is
    // written only when it differs.
    let skl = Config::for_pci(PciKey::new(PciId::new(0x8086, 0xa170))).unwrap();
    let (_sim, ctrl) = world_with(ModelConfig::default(), skl);
    pci.set16(
        regs::INTEL_SCH_HDA_DEVC,
        regs::INTEL_SCH_HDA_DEVC_NOSNOOP | 0x0021,
    );
    assert_eq!(ctrl.init_pci(&pci), Some(true));
    assert_eq!(pci.get16(regs::INTEL_SCH_HDA_DEVC), 0x0021);
    assert_eq!(ctrl.init_pci(&pci), Some(true), "already as wanted");
    let mut skl_off = skl;
    skl_off.snoop = false;
    let (_sim, ctrl) = world_with(ModelConfig::default(), skl_off);
    assert_eq!(ctrl.init_pci(&pci), Some(false));
    assert_eq!(
        pci.get16(regs::INTEL_SCH_HDA_DEVC),
        regs::INTEL_SCH_HDA_DEVC_NOSNOOP | 0x0021
    );
}

/// The control futures are `Send` when the caller's types are (D5.4), and
/// their sizes are what an embedder pinning them in a static needs (the
/// README records them).
#[test]
fn control_futures_are_send() {
    use hda::codec::Codec;
    use hda::stream::{Direction, PeriodGeometry};
    use hw::dma::HostDma;
    use hw::testing::assert_send;
    use hw::{Mmio, NopHal};

    /// A register block that reads zero and is `Sync` (`ArrayMmio` is
    /// `Cell`-based, so a future holding `&ArrayMmio` is not `Send`).
    struct Bar0;
    impl Mmio for Bar0 {
        fn read32(&self, _: usize) -> u32 {
            0
        }
        fn write32(&self, _: usize, _: u32) {}
        fn read16(&self, _: usize) -> u16 {
            0
        }
        fn write16(&self, _: usize, _: u16) {}
        fn read8(&self, _: usize) -> u8 {
            0
        }
        fn write8(&self, _: usize, _: u8) {}
    }
    type D = HostDma<Vec<u8>>;
    let hal = NopHal::<Bar0, D>::new();
    let page = || HostDma::new(vec![0; 4096], sim::BusAddr(0x10_0000));
    let mut ctrl = hda::Controller::new(Bar0, page(), Some(page()), qemu_config()).unwrap();
    let mut s = ctrl.stream(Bar0, 4, page()).unwrap();
    let segs = [hda::Segment::new(sim::BusAddr(0x20_0000), 8192)];
    let geom = PeriodGeometry {
        buffer_bytes: 8192,
        period_bytes: 4096,
    };
    let verb = Verb::get_parameter(0, 0, param::VENDOR_ID).unwrap();
    let mut sizes = Vec::new();
    macro_rules! check {
        ($name:literal, $fut:expr) => {{
            let f = $fut;
            assert_send(&f);
            sizes.push(($name, size_of_val(&f)));
        }};
    }
    check!("init_chip", ctrl.init_chip(&hal, true));
    check!("detect_codecs", ctrl.detect_codecs(&hal));
    check!("exec_verb", ctrl.exec_verb(&hal, verb));
    check!("bus_reset", ctrl.bus_reset(&hal));
    check!(
        "Codec::<32>::identify",
        Codec::<32>::identify(&hal, &mut ctrl, 0)
    );
    check!(
        "prepare_stream",
        ctrl.prepare_stream(&hal, &mut s, &segs, geom, FMT_48K_16_2, false)
    );
    {
        let mut group = [&mut s];
        check!("start_streams", ctrl.start_streams(&hal, &mut group));
        check!("stop_streams", ctrl.stop_streams(&hal, &mut group));
    }
    assert_eq!(ctrl.stream_index(Direction::Playback, 0), Some(4));
    for (name, size) in &sizes {
        println!("{name}: {size} bytes");
    }
    assert!(sizes.iter().all(|(_, n)| *n < 8192), "{sizes:?}");
}
