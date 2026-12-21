//! Faults the model injects, identification failures, the interrupt
//! handshake, the recovery ladder, and the version and property
//! workarounds `dwc3_core_init()` applies.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use common::*;
use dwc3::ctrl::{Config, Controller, Escalation, State, Timeouts};
use dwc3::event::Irq;
use dwc3::gadget::GadgetState;
use dwc3::quirks::{Properties, Quirks};
use dwc3::regs::{
    DCTL, Dctl, GCTL, GEVNTSIZ, GUCTL1, GUCTL2, GUCTL3, GUSB2PHYCFG, GUSB3PIPECTL, Gctl, Gevntsiz,
    Guctl1, Guctl2, Guctl3, Gusb2phycfg, Gusb3pipectl,
};
use dwc3::{Error, Fault, Unsupported, Wait};
use dwc3_model::{Dwc3Model, Fault as MFault, ModelConfig};
use hw::Mmio;
use sim::{DMA_BASE, Sim};
use usb::wire::ch9::Speed;

#[test]
fn not_a_designware_core() {
    let sim = Sim::new(
        Dwc3Model::new(ModelConfig {
            snpsid: 0x1234_5678,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let e = Controller::new(sim.mmio(), Config::new(Properties::LINUX)).err();
    assert_eq!(
        e,
        Some(Error::Unsupported(Unsupported::NotDwc3 {
            snpsid: 0x1234_5678
        }))
    );
}

#[test]
fn gone_at_attach() {
    let sim = Sim::new(Dwc3Model::new(ModelConfig::default()), DMA_BASE);
    sim.with_device(|m, _| m.vanish());
    let e = Controller::new(sim.mmio(), Config::new(Properties::LINUX)).err();
    assert_eq!(e, Some(Error::Gone));
}

#[test]
fn soft_reset_timeout_fails_init() {
    let mut w = world(ModelConfig::default());
    w.sim.with_device(|m, _| m.inject(MFault::SoftResetStuck));
    let World { sim, ctrl, ev } = &mut w;
    let e = sim.run(ctrl.init(&*sim, ev)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::CoreSoftReset,
            ..
        }
    ));
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(ctrl.escalation(&e), Escalation::Reinit);
}

#[test]
fn dwc31_soft_reset_is_polled_slowly_with_the_phy_delay() {
    // DWC_usb31 1.70a: the fast poll and the 50 ms (here 50 µs) PHY delay.
    let cfg = ModelConfig {
        snpsid: 0x3331_0000,
        ver_number: dwc3::wire::hwparams::rev::DWC31_170A,
        ..ModelConfig::default()
    };
    let mut w = world(cfg);
    let World { sim, ctrl, ev } = &mut w;
    assert!(ctrl.detected().version.needs_phy_sync_delay());
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    // STAR 9001346572 on 1.70a: the USB 2 internal retry is disabled.
    assert!(sim.mmio().read(GUCTL3).is_set(Guctl3::USB20_RETRY_DISABLE));
    // No ENDXFER polling on DWC_usb31.
    assert!(!sim.mmio().read(GUCTL2).is_set(Guctl2::RST_ACTBITLATER));
    let ev_lines = sim.events();
    assert!(
        ev_lines.iter().any(|l| l.contains("CoreSoftReset")),
        "{ev_lines:?}"
    );
    // DWC_usb31 1.90a: the slow bound (polled every 200 µs in `fast()`).
    let cfg = ModelConfig {
        snpsid: 0x3331_0000,
        ver_number: dwc3::wire::hwparams::rev::DWC31_190A,
        soft_reset_latency: std::time::Duration::from_micros(500),
        ..ModelConfig::default()
    };
    let mut w = world(cfg);
    let World { sim, ctrl, ev } = &mut w;
    assert!(ctrl.detected().version.slow_soft_reset());
    sim.run(ctrl.init(&*sim, ev))
        .expect("a reset longer than the fast bound");
}

#[test]
fn run_stop_never_clears_halt() {
    let mut w = world(ModelConfig::default());
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    sim.run(ctrl.start(&*sim, ev)).unwrap();
    let mut g = ctrl.gadget(sim.mmio(), sim.alloc(2048, 64)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::NeverRuns));
    let e = sim.run(g.connect(&*sim, ev)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::RunStop,
            ..
        }
    ));
    assert_eq!(g.state(), GadgetState::Failed);
    // The PHY bracket around Run/Stop was closed again.
    assert_eq!(g.phy_guard().depth(), 0);
    assert!(sim.mmio().read(GUSB2PHYCFG).is_set(Gusb2phycfg::SUSPHY));
}

#[test]
fn halt_never_comes_on_disconnect() {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(MFault::NeverHalts));
    let e = w
        .sim
        .run(g.disconnect(&w.sim, &mut w.ev, &mut |_| {}))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::RunStop,
            ..
        }
    ));
    assert!(!w.sim.mmio().read(DCTL).is_set(Dctl::RUN_STOP));
}

#[test]
fn stuck_endpoint_command_times_out_and_restores_the_phy() {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    let mut f = Function::new(&w.sim);
    for h in plug(&mut w, &mut g, Speed::High) {
        f.route(&w.sim, &mut g, h);
    }
    enumerate(&mut w, &mut g, &mut f);
    w.sim.with_device(|m, _| m.inject(MFault::StuckCommand(3)));
    let ep = f.inp.as_mut().unwrap();
    let e = w.sim.run(g.set_halt(&w.sim, ep, true)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::EpCommand(3),
            ..
        }
    ));
    assert_eq!(g.phy_guard().depth(), 0);
    assert!(w.sim.mmio().read(GUSB2PHYCFG).is_set(Gusb2phycfg::ENBLSLPM));
}

#[test]
fn irq_masks_until_the_batch_is_acknowledged() {
    let mut w = world(ModelConfig::default());
    let mut g = bring_up(&mut w);
    let irq = w.ev.irq_handle(w.sim.mmio());
    assert_eq!(irq.take_irq(), Irq::NotOurs);
    let now = w.sim.now();
    w.sim.with_device(|m, _| m.attach(Speed::High, now));
    w.sim.advance(std::time::Duration::from_millis(1));
    assert!(w.sim.irq_asserted());
    assert_eq!(irq.take_irq(), Irq::Events);
    assert!(w.sim.mmio().read(GEVNTSIZ).is_set(Gevntsiz::INTMASK));
    assert!(!w.sim.irq_asserted(), "masked");
    assert_eq!(irq.take_irq(), Irq::Handling);
    let hs = events(&w.sim, &mut g, &mut w.ev);
    assert!(hs.contains(&dwc3::Handled::Reset));
    assert!(!w.sim.mmio().read(GEVNTSIZ).is_set(Gevntsiz::INTMASK));
    assert_eq!(irq.take_irq(), Irq::NotOurs);
    assert_eq!(w.sim.with_device(|m, _| m.event_count()), 0);
}

#[test]
fn removal_stops_event_dma_and_deasserts_irq() {
    for attached in [false, true] {
        let mut w = world(ModelConfig::default());
        let _g = bring_up(&mut w);
        let irq = w.ev.irq_handle(w.sim.mmio());
        w.sim.with_device(|m, cx| m.attach(Speed::High, cx.now()));
        if attached {
            w.sim.advance(hw::time::ms(1));
        }
        assert_eq!(w.sim.irq_asserted(), attached);
        let count = w.sim.with_device(|m, _| {
            m.vanish();
            m.event_count()
        });
        assert!(!w.sim.irq_asserted());
        w.sim.advance(hw::time::ms(10));
        w.sim.with_device(|m, cx| {
            m.detach(cx);
            assert_eq!(m.event_count(), count);
        });
        assert_eq!(irq.take_irq(), Irq::Gone);
    }
}

#[test]
fn event_count_overflow_escalates() {
    let mut w = world(ModelConfig::default());
    let _g = bring_up(&mut w);
    w.sim.with_device(|m, _| m.inject(MFault::CountOverflow));
    let irq = w.ev.irq_handle(w.sim.mmio());
    assert_eq!(irq.take_irq(), Irq::Overflow { count: 4100 });
    let e = w.ev.batch(&w.sim).err().expect("overflow");
    assert_eq!(
        e,
        Error::Device(Fault::EventCount {
            count: 4100,
            len: 4096
        })
    );
    let c = &mut w.ctrl;
    assert_eq!(c.escalation(&e), Escalation::Reinit);
    assert_eq!(c.escalation(&e), Escalation::Reinit);
    assert_eq!(c.escalation(&e), Escalation::Reinit);
    assert_eq!(c.escalation(&e), Escalation::GiveUp);
    c.recovered();
    assert_eq!(c.escalation(&e), Escalation::Reinit);
    assert_eq!(c.escalation(&Error::Gone), Escalation::Remove);
}

#[test]
fn amd_properties_program_the_phys() {
    let key = hw::PciKey::new(hw::pci::PciId::new(hw::pci::vendor::AMD, 0x7912));
    let mut c = Config::for_pci(key).unwrap();
    c.timeouts = fast();
    let mut w = world_with(ModelConfig::default(), &c);
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    let p = sim.mmio().read(GUSB3PIPECTL);
    for f in [
        Gusb3pipectl::U2SSINP3OK,
        Gusb3pipectl::REQP1P2P3,
        Gusb3pipectl::DEPOCHANGE,
        Gusb3pipectl::LFPSFILT,
        Gusb3pipectl::RX_DETOPOLL,
    ] {
        assert!(p.is_set(f), "{p:?}");
    }
    assert_eq!(p.get(Gusb3pipectl::DEP1P2P3), 1);
    assert!(!p.is_set(Gusb3pipectl::UX_EXIT_PX));
    let g = sim.mmio().read(GCTL);
    assert!(g.is_set(Gctl::U2EXIT_LFPS));
    // disable_scramble only on FPGA builds.
    assert!(!g.is_set(Gctl::DISSCRAMBLE));
    // AMD disables both PHYs' suspend: the gadget start leaves them off.
    sim.run(ctrl.start(&*sim, ev)).unwrap();
    let mut gd = ctrl.gadget(sim.mmio(), sim.alloc(2048, 64)).unwrap();
    sim.run(gd.connect(&*sim, ev)).unwrap();
    assert!(!sim.mmio().read(GUSB2PHYCFG).is_set(Gusb2phycfg::SUSPHY));
    assert!(!sim.mmio().read(GUSB3PIPECTL).is_set(Gusb3pipectl::SUSPHY));
}

#[test]
fn version_workarounds() {
    // DWC_usb3 3.30a: ENDXFER polling, L1 exit by hardware, L1/L2
    // decoupled.
    let mut w = world(ModelConfig::default());
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    assert!(sim.mmio().read(GUCTL2).is_set(Guctl2::RST_ACTBITLATER));
    let g1 = sim.mmio().read(GUCTL1);
    assert!(g1.is_set(Guctl1::DEV_L1_EXIT_BY_HW) && g1.is_set(Guctl1::DEV_DECOUPLE_L1L2_EVT));
    assert!(!sim.mmio().read(GCTL).is_set(Gctl::U2RSTECN));
    // DWC_usb3 1.85a: U2RSTECN and none of the GUCTL1 bits.
    let mut w = world(ModelConfig {
        snpsid: 0x5533_185a,
        ..ModelConfig::default()
    });
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    assert!(sim.mmio().read(GCTL).is_set(Gctl::U2RSTECN));
    assert_eq!(sim.mmio().read(GUCTL1).0, 0);
    assert_eq!(ctrl.detected().imod_interval, 0);
}

#[test]
fn properties_with_quirks_and_clocks() {
    let props = Properties {
        ref_clk_hz: 19_200_000,
        susp_clk_hz: 32_000,
        fladj: 0x20,
        gsbuscfg0_reqinfo: Some(0x2222),
        ..Properties::LINUX
            .with(Quirks::DIS_ENBLSLPM)
            .with(Quirks::PARKMODE_DISABLE_SS)
    };
    let mut c = Config::new(props);
    c.timeouts = Timeouts { ..fast() };
    let mut w = world_with(ModelConfig::default(), &c);
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    let r = sim.mmio();
    assert!(!r.read(GUSB2PHYCFG).is_set(Gusb2phycfg::ENBLSLPM));
    assert!(r.read(GUCTL1).is_set(Guctl1::PARKMODE_DISABLE_SS));
    assert_eq!(r.read(GCTL).get(Gctl::PWRDNSCALE), 2);
    assert_eq!(
        r.read(dwc3::regs::GUCTL).get(dwc3::regs::Guctl::REFCLKPER),
        52
    );
    let f = r.read(dwc3::regs::GFLADJ);
    assert_eq!(f.get(dwc3::regs::Gfladj::FLADJ_30MHZ), 0x20);
    assert_eq!(f.get(dwc3::regs::Gfladj::REFCLK_FLADJ), 200);
    assert_eq!(
        r.read(dwc3::regs::GSBUSCFG0)
            .get(dwc3::regs::Gsbuscfg0::REQINFO),
        0x2222
    );
}
