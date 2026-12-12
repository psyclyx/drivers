//! Probe and boot on every DSP generation the model emulates: cAVS 1.5
//! (APL), 1.8 (CNL), 2.0 (ICL: ICCMAX and the HPRO core), 2.5 (TGL, IPC3
//! and IPC4), ACE 1.0 (MTL), 2.0 (LNL), 3.0 (PTL).

mod common;

use common::*;
use sim::trace;
use sof::regs::{self, Adspcs};
use sof::wire::fsr::{Fsr, RomFamily};
use sof::wire::ipc4::FwVersion;
use sof::{IpcLayout, State};
use sof_model::{DSP_BAR, ModelConfig, PP_CAP, SPIB_CAP};

fn boots(cfg: ModelConfig) -> (S, Ctrl) {
    let (sim, mut ctrl, pci) = world(cfg);
    bring_up(&sim, &mut ctrl, &pci);
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(sim.with_device(|m, _| m.boots()), 1);
    (sim, ctrl)
}

#[test]
fn tgl_ipc3_probes_and_boots() {
    let cfg = ModelConfig::tgl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    let f = file(&cfg, 0x2000);
    let img = image(&ctrl, &f);
    let mut l = loader(&sim, ctrl.chip());
    ctrl.init_pci(&pci);
    assert_eq!(pci.get32(regs::cfg::PCI_TCSEL) & 7, 0, "TCSEL cleared");
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    assert_eq!(ctrl.state(), State::Probed);
    let d = ctrl.detected();
    assert_eq!(d.caps.pp, Some(PP_CAP as u16));
    assert_eq!(d.caps.spib, Some(SPIB_CAP as u16));
    assert_eq!((d.num_capture, d.num_playback), (7, 9));
    assert!(sim.with_device(|m, _| m.ppctl()) & regs::Ppctl::GPROCEN.mask() != 0);

    sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
    assert_eq!(ctrl.state(), State::Running);
    // The ROM got exactly the payload after the manifest.
    assert_eq!(sim.with_device(|m, _| m.downloaded().to_vec()), img.payload);
    let d = ctrl.detected();
    let ready = d.fw.ready.expect("FW_READY read");
    assert_eq!(ready.version.tag_str(), "v2.2");
    assert_eq!(d.fw.boxes.dsp_box, (0x81000, 0x1000));
    assert_eq!(d.fw.boxes.host_box, (0xa0000, 0x1000));
    assert_eq!(d.fw.boxes.exception, 0xc0800);
    assert_eq!(d.boot_attempts, 1);
    assert_eq!(d.cores, 1);
    assert!(d.imr_supported, "D3_PERSISTENT");
    assert!(d.l1_disabled, "the code-loader stream forbade DMI L1");
    assert_eq!(d.fifo_size, 0x40);
    // Clock gating back on, power gating allowed again.
    assert!(pci.get32(regs::cfg::PCI_CGCTL) & regs::cfg::PCI_CGCTL_ADSPDCGE != 0);
    assert_eq!(
        pci.get32(regs::cfg::PCI_PGCTL) & regs::cfg::PCI_PGCTL_ADSPPGD,
        0
    );
    // L1 stays off: a stream forbade it.
    assert_eq!(sim.with_device(|m, _| m.em2()) & regs::Em2::L1SEN.mask(), 0);
    // Core 0 runs, the TGL host-managed mask is core 0 only.
    let cs = Adspcs(sim.with_device(|m, _| m.adspcs()));
    assert_eq!(cs.get(Adspcs::CPA), 1);
    assert_eq!(cs.get(Adspcs::CRST) | cs.get(Adspcs::CSTALL), 0);
    // The purge doorbell named the code-loader stream (tag 1).
    let t = sim.trace();
    let req = wr(&t, DSP_BAR + regs::CNL_DSP_REG_HIPCIDR.offset);
    assert_eq!(req[0], u64::from(sof::ipc::rom_purge(1, false)));
    // The stream ran with tag 1 on the first playback descriptor.
    let sd = regs::sd_base(7);
    let ctl_writes = wr(&t, sd);
    assert!(
        ctl_writes
            .iter()
            .any(|v| v & 2 != 0 && (v >> 20) & 0xf == 1)
    );
}

#[test]
fn apl_boots_on_the_cavs15_doorbells() {
    let (sim, ctrl) = boots(ModelConfig::apl());
    assert_eq!(ctrl.chip().ipc, IpcLayout::Cavs15);
    let t = sim.trace();
    assert!(trace::count_writes(&t, DSP_BAR + regs::HDA_DSP_REG_HIPCI.offset) >= 1);
    assert_eq!(
        trace::count_writes(&t, DSP_BAR + regs::CNL_DSP_REG_HIPCIDR.offset),
        0
    );
    // APL powers both host-managed cores for the ROM, then core 1 down.
    let cs = Adspcs(sim.with_device(|m, _| m.adspcs()));
    assert_eq!(cs.get(Adspcs::CPA), 1);
    // PROCEN_FMT: PPCTL's stream bit was cleared around SD_FORMAT.
    let ppctl = wr(&t, PP_CAP + 4);
    assert!(
        ppctl
            .windows(2)
            .any(|w| w[0] & (1 << 6) != 0 && w[1] & (1 << 6) == 0)
    );
}

#[test]
fn cnl_boots() {
    let (sim, ctrl) = boots(ModelConfig::cnl());
    // Four host-managed cores powered for the ROM, three powered down again.
    assert_eq!(ctrl.detected().cores, 1);
    let cs = Adspcs(sim.with_device(|m, _| m.adspcs()));
    assert_eq!(cs.get(Adspcs::SPA), 1);
    // The SSPs were set to clock and frame consumer.
    let t = sim.trace();
    for i in 0..3 {
        let v = wr(&t, DSP_BAR + ctrl.chip().ssp_ssc1(i).offset);
        let cbp = u64::from(regs::SSP_SET_CBP_CFP);
        assert_eq!(v[0] & cbp, cbp);
    }
}

#[test]
fn icl_boots_with_iccmax_and_holds_the_hpro_core() {
    let (sim, ctrl) = boots(ModelConfig::icl());
    let t = sim.trace();
    // The capture stream (descriptor 0) ran during the download.
    assert!(wr(&t, regs::sd_base(0)).iter().any(|v| v & 2 != 0));
    // The guard band was raised to 95 and restored.
    let ltrp = wr(&t, regs::HDA_VS_INTEL_LTRP.offset);
    // Linux masks 95 into the 6-bit field: 31.
    assert_eq!(ltrp, [0x1f, 0x20]);
    assert_eq!(sim.with_device(|m, _| m.ltrp()), 0x20);
    // Core 3 powered and stalled (HPRO: no LPRO token in the manifest).
    let cs = Adspcs(sim.with_device(|m, _| m.adspcs()));
    assert_eq!(cs.get(Adspcs::CPA) & 0b1001, 0b1001);
    assert_ne!(cs.get(Adspcs::CSTALL) & 0b1000, 0);
    assert_eq!(ctrl.detected().cores, 0b1001);
}

#[test]
fn tgl_ipc4_boots_and_reads_the_fw_config() {
    let (_sim, ctrl) = boots(ModelConfig::tgl_ipc4());
    let c = ctrl.detected().fw.config.expect("FW_CONFIG");
    assert_eq!(
        c.version,
        Some(FwVersion {
            major: 2,
            minor: 12,
            hotfix: 0,
            build: 1
        })
    );
    assert_eq!(c.max_libs, Some(4));
    assert_eq!(c.dl_mailbox_bytes, Some(4096));
    assert_eq!(ctrl.channel().host_box.offset, 0xa0000);
    assert_eq!(ctrl.channel().dsp_box.offset, 0x81000);
}

#[test]
fn ace_generations_boot() {
    for cfg in [ModelConfig::mtl(), ModelConfig::lnl(), ModelConfig::ptl()] {
        let id = cfg.device_id;
        let (sim, ctrl) = boots(cfg);
        assert!(ctrl.chip().ip.is_ace(), "{id:#x}");
        assert_eq!(ctrl.channel().host_box.offset, 0x18_8000);
        assert_eq!(ctrl.channel().dsp_box.offset, 0x18_1000);
        assert!(ctrl.detected().imr_supported);
        assert!(!ctrl.detected().l1_disabled, "ACE does not touch EM2");
        let st = ctrl.rom_status();
        assert_eq!(st.family, RomFamily::Ace);
        assert_eq!(st.fsr.state(), Fsr(5).state());
        let t = sim.trace();
        assert!(trace::count_writes(&t, DSP_BAR + regs::MTL_DSP_REG_HFIPCXIDR.offset) >= 1);
        // The power-gating control the generation uses was written.
        let pw = match ctrl.chip().boot {
            sof::Boot::Ace { pwrctl, .. } => pwrctl.offset,
            _ => unreachable!(),
        };
        assert!(!wr(&t, DSP_BAR + pw).is_empty(), "{id:#x}");
        assert_eq!(ctrl.detected().fw.config.unwrap().max_pipelines, Some(16));
    }
}

#[test]
fn power_down_then_boot_again_and_from_imr() {
    let cfg = ModelConfig::tgl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    let mut l = bring_up(&sim, &mut ctrl, &pci);
    sim.run(ctrl.power_down(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Off);
    assert!(!sim.with_device(|m, _| m.running()));
    assert_eq!(
        Adspcs(sim.with_device(|m, _| m.adspcs())).get(Adspcs::CPA),
        0
    );
    // IMR: the firmware persisted, no download.
    sim.run(ctrl.boot_imr(&sim, &pci)).unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(sim.with_device(|m, _| m.boots()), 2);
    // A full boot again, with the loader kept from the first.
    sim.run(ctrl.power_down(&sim)).unwrap();
    let f = file(&cfg, 0x2000);
    let img = image(&ctrl, &f);
    sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.boots()), 3);
    let (_bdl, _data, ic) = l.into_buffers();
    assert!(ic.is_some(), "TGL carries the ICCMAX pair");
}

#[test]
fn events_name_every_wait_and_transition() {
    let (sim, _ctrl) = boots(ModelConfig::mtl());
    let ev = sim.events();
    assert!(ev.iter().any(|e| e.contains("Handoff")), "{ev:?}");
    assert!(ev.iter().any(|e| e.contains("RomAck")), "{ev:?}");
    assert!(ev.iter().any(|e| e.contains("FwReady")), "{ev:?}");
    assert!(ev.iter().any(|e| e.contains("Running")), "{ev:?}");
}

#[test]
fn polled_operation_leaves_interrupts_off_and_irq_handle_reads_ipc() {
    let cfg = ModelConfig::cnl();
    let mut config = config_for(&cfg);
    config.interrupts = false;
    let (sim, mut ctrl, pci) = world_with(cfg.clone(), &config);
    bring_up(&sim, &mut ctrl, &pci);
    let t = sim.trace();
    let ge = u64::from(regs::INT_GLOBAL_EN | regs::INT_CTRL_EN);
    assert!(
        wr(&t, regs::SOF_HDA_INTCTL.offset)
            .iter()
            .all(|v| v & ge == 0)
    );
    assert!(
        wr(&t, PP_CAP + 4)
            .iter()
            .all(|v| v & u64::from(regs::Ppctl::PIE.mask()) == 0)
    );
    // With interrupts on, a pending firmware message shows in take_irq.
    let (sim, mut ctrl, pci) = world(cfg);
    bring_up(&sim, &mut ctrl, &pci);
    sim.with_device(|m, _| m.notify3(sof::wire::ipc3::glb::TRACE_MSG, &[]));
    sim.advance(core::time::Duration::from_micros(10));
    let h = ctrl.irq_handle();
    let irq = h.take_irq();
    assert!(!irq.is_none() && irq.ipc, "{irq:?}");
    assert!(ctrl.on_irq(irq));
    let mut buf = [0u8; 64];
    assert!(matches!(
        ctrl.poll(&mut buf).unwrap(),
        Some(sof::Inbound::Notification(_))
    ));
}
