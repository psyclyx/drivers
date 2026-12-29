//! Dual role: the mode `dr_mode` and the synthesised mode give, the role
//! switch (`__dwc3_set_mode()`) both ways with the core reset between, and
//! host role handing the xHCI window to `halos-xhci` over the same
//! register block.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use common::*;
use dwc3::ctrl::{Config, Controller, Role, RoleChange, State, XhciProps};
use dwc3::gadget::Handled;
use dwc3::quirks::{DrMode, Properties, Quirks};
use dwc3::regs::{GCTL, GSTS, GUSB2PHYCFG, Gctl, Gsts, Gusb2phycfg};
use dwc3::{Error, Unsupported};
use dwc3_model::{Dwc3Model, ModelConfig};
use hw::Mmio;
use sim::{DMA_BASE, Sim};
use usb::wire::ch9::Speed;

fn otg_config() -> Config {
    let mut c = Config::new(
        Properties::LINUX
            .dr_mode(DrMode::Otg)
            .with(Quirks::USB_ROLE_SWITCH),
    );
    c.timeouts = fast();
    c
}

#[test]
fn role_switch_device_to_host_and_back() {
    let mut w = world_with(ModelConfig::default(), &otg_config());
    let World { sim, ctrl, ev } = &mut w;
    assert_eq!(ctrl.detected().dr_mode, DrMode::Otg);
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    // The role switch starts in its default role: peripheral.
    assert_eq!(sim.run(ctrl.start(&*sim, ev)).unwrap(), RoleChange::Device);
    let mut g = ctrl.gadget(sim.mmio(), sim.alloc(2048, 64)).unwrap();
    sim.run(g.connect(&*sim, ev)).unwrap();
    sim.run(g.disconnect(&*sim, ev, &mut |_| {})).unwrap();

    // To host: the core reset, PRTCAPDIR, root ports off, the window.
    sim.clear_trace();
    let rc = sim.run(ctrl.set_role(&*sim, Role::Host, ev)).unwrap();
    let RoleChange::Host(h) = rc else {
        panic!("{rc:?}")
    };
    assert_eq!(ctrl.state(), State::Host);
    assert!(
        h.props
            .contains(XhciProps::SG_TRB_CACHE_SIZE | XhciProps::WRITE_64_HI_LO)
    );
    assert!(!h.props.contains(XhciProps::BROKEN_PORT_PED));
    assert_eq!((h.base, h.len, h.num_hc_interrupters), (0, 0x8000, 1));
    assert_eq!(h.ports_powered_off, 2);
    let t = sim.trace();
    let resets = sim::trace::writes(&t, GCTL.offset)
        .into_iter()
        .filter(|(_, v)| v & (1 << 11) != 0)
        .count();
    assert_eq!(resets, 1, "GCTL.CORESOFTRESET pulsed once");
    assert_eq!(sim.mmio().read(GCTL).get(Gctl::PRTCAPDIR), 1);
    assert_eq!(sim.mmio().read(GSTS).get(Gsts::CURMOD), 1);
    assert_eq!(ctrl.current_mode(), Some(Role::Host));
    // The PHY suspend bits were cleared for the switch.
    assert!(!sim.mmio().read(GUSB2PHYCFG).is_set(Gusb2phycfg::SUSPHY));

    // halos-xhci drives the window dwc3 handed over.
    let xq = xhci::Quirks::WRITE_64_HI_LO | xhci::Quirks::SG_TRB_CACHE_SIZE_QUIRK;
    let x = xhci::Controller::new(ctrl.xhci_window(), xhci::Config::new(xq)).expect("xhci attach");
    assert_eq!(x.capabilities().max_ports(), 2);
    sim.run(x.halt(&*sim)).expect("xhci halt");
    sim.run(x.reset(&*sim)).expect("xhci reset");
    ctrl.host_started();
    assert!(sim.mmio().read(GUSB2PHYCFG).is_set(Gusb2phycfg::SUSPHY));

    // And back to device: susphy on for the exit, core reset, soft reset,
    // the event buffer again; enumeration works.
    let rc = sim.run(ctrl.set_role(&*sim, Role::Device, ev)).unwrap();
    assert_eq!(rc, RoleChange::Device);
    assert_eq!(sim.mmio().read(GCTL).get(Gctl::PRTCAPDIR), 2);
    let mut g = ctrl.gadget(sim.mmio(), sim.alloc(2048, 64)).unwrap();
    sim.run(g.connect(&*sim, ev)).unwrap();
    let mut f = Function::new(&w.sim);
    let seen = plug(&mut w, &mut g, Speed::High);
    assert!(seen.contains(&Handled::Reset));
    enumerate(&mut w, &mut g, &mut f);
    // Same role again: nothing happens.
    let World { sim, ctrl, ev } = &mut w;
    assert_eq!(
        sim.run(ctrl.set_role(&*sim, Role::Device, ev)).unwrap(),
        RoleChange::Unchanged
    );
}

#[test]
fn host_dr_mode_hands_over_at_start() {
    let mut c = Config::new(Properties::LINUX.dr_mode(DrMode::Host));
    c.timeouts = fast();
    let mut w = world_with(ModelConfig::default(), &c);
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    let rc = sim.run(ctrl.start(&*sim, ev)).unwrap();
    assert!(matches!(rc, RoleChange::Host(_)));
    assert!(matches!(
        ctrl.gadget(sim.mmio(), sim.alloc(2048, 64)),
        Err(Error::Invalid(_))
    ));
    // dr_mode host is not a role switch.
    assert_eq!(
        sim.run(ctrl.set_role(&*sim, Role::Device, ev)).unwrap_err(),
        Error::Unsupported(Unsupported::Role)
    );
    ctrl.exit(&*sim);
    assert_eq!(ctrl.state(), State::Stopped);
    assert_eq!(sim.mmio().read(GCTL).get(Gctl::PRTCAPDIR), 2);
}

#[test]
fn host_only_core_counts_root_ports() {
    let mut cfg = ModelConfig::default();
    cfg.hwparams[0] = (cfg.hwparams[0] & !3) | 1;
    cfg.xhci.usb2_ports = 2;
    cfg.xhci.usb3_ports = 2;
    let sim = Sim::new(Dwc3Model::new(cfg), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), Config::new(Properties::LINUX)).unwrap();
    let d = ctrl.detected();
    assert_eq!(d.dr_mode, DrMode::Host);
    assert_eq!((d.usb2_ports, d.usb3_ports), (2, 2));
}

#[test]
fn gadget_only_core_refuses_host_mode() {
    let mut cfg = ModelConfig::default();
    cfg.hwparams[0] &= !3;
    let sim = Sim::new(Dwc3Model::new(cfg.clone()), DMA_BASE);
    let e = Controller::new(
        sim.mmio(),
        Config::new(Properties::LINUX.dr_mode(DrMode::Host)),
    );
    assert_eq!(e.err(), Some(Error::Unsupported(Unsupported::Role)));
    let c = Controller::new(sim.mmio(), Config::new(Properties::LINUX)).unwrap();
    assert_eq!(c.detected().dr_mode, DrMode::Peripheral);
}

#[test]
fn intel_peripheral_mode_has_no_role_switch() {
    let mut w = world(ModelConfig::default());
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    sim.run(ctrl.start(&*sim, ev)).unwrap();
    assert_eq!(
        sim.run(ctrl.set_role(&*sim, Role::Host, ev)).unwrap_err(),
        Error::Unsupported(Unsupported::Role)
    );
}

#[test]
fn otg_without_a_role_source_needs_the_otg_block() {
    // DWC_usb3 3.00a has the OTG block, so dr_mode stays OTG.
    let cfg = ModelConfig {
        snpsid: 0x5533_300a,
        ..ModelConfig::default()
    };
    let mut c = Config::new(Properties::LINUX);
    c.timeouts = fast();
    let mut w = world_with(cfg, &c);
    let World { sim, ctrl, ev } = &mut w;
    assert_eq!(ctrl.detected().dr_mode, DrMode::Otg);
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    assert_eq!(
        sim.run(ctrl.start(&*sim, ev)).unwrap_err(),
        Error::Unsupported(Unsupported::OtgBlock)
    );
}

#[test]
fn amd_mendocino_starts_as_host() {
    let cfg = ModelConfig {
        device_id: 0,
        ..ModelConfig::default()
    };
    let key = hw::PciKey::new(hw::pci::PciId::new(hw::pci::vendor::AMD, 0x163a));
    let mut c = Config::for_pci(key).unwrap();
    c.timeouts = fast();
    let mut w = world_with(cfg, &c);
    let World { sim, ctrl, ev } = &mut w;
    sim.run(ctrl.init(&*sim, ev)).unwrap();
    let rc = sim.run(ctrl.start(&*sim, ev)).unwrap();
    let RoleChange::Host(h) = rc else {
        panic!("{rc:?}")
    };
    // 3.30a: Port Disable works.
    assert!(!h.props.contains(XhciProps::BROKEN_PORT_PED));
}
