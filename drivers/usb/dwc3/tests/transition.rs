//! Role handover cancellation, checked state and loss of the shared block.
mod common;
use common::{World, fast, world_with};
use dwc3::{
    Config, Controller, DrMode, Error, EventBuffer, Fault, Invalid, Properties, Quirks, Role,
    RoleChange, State,
    ctrl::count_ports,
    regs::{DCTL, DSTS, Dctl, Dsts, GCTL, GEVNTSIZ, Gctl, Gevntsiz, xhci as port},
    wire::hwparams::rev,
};
use dwc3_model::{Dwc3Model, Fault as Inject, ModelConfig};
use hw::{
    Mmio,
    testing::PresetMmio,
    time::{ms, us},
};
use probe::fault::{DropWrites, Faulty, Removal, Stuck};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn otg() -> Config {
    let mut cfg = Config::new(
        Properties::LINUX
            .dr_mode(DrMode::Otg)
            .with(Quirks::USB_ROLE_SWITCH | Quirks::DIS_U2_SUSPHY | Quirks::DIS_SPLIT),
    );
    cfg.timeouts = fast();
    cfg
}
fn early() -> ModelConfig {
    ModelConfig {
        snpsid: 0x3331_0000,
        ver_number: rev::DWC31_170A,
        ..ModelConfig::default()
    }
}

#[test]
fn init_and_default_switch_retry_without_repeating_csftreset() {
    let World {
        sim: s,
        mut ctrl,
        mut ev,
    } = world_with(early(), &otg());
    for limit in [us(1), us(12)] {
        assert_eq!(s.run_within(limit, ctrl.init(&s, &mut ev)), None);
        assert_eq!(ctrl.state(), State::Initializing);
        assert_eq!(ctrl.switching_to(), None);
        assert_eq!(
            s.run(ctrl.start(&s, &mut ev)),
            Err(Invalid::WrongRole.into())
        );
        assert_eq!(s.with_device(|m, _| m.stats.soft_resets), 1);
    }
    let before = s.now();
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    assert!(s.now().since(before) >= fast().phy_sync);
    assert_eq!(s.with_device(|m, _| m.stats.soft_resets), 1);
    assert_eq!(s.run_within(us(2), ctrl.start(&s, &mut ev)), None);
    assert_eq!(ctrl.switching_to(), Some(Role::Device));
    assert_eq!(ctrl.role(), None);
    assert_eq!(s.run(ctrl.start(&s, &mut ev)), Ok(RoleChange::Device));
    assert_eq!(s.with_device(|m, _| m.stats.soft_resets), 2);
    assert_eq!(ctrl.role(), Some(Role::Device));
}

#[test]
fn both_directions_keep_new_owners_out_until_handoff() {
    let World {
        sim: s,
        mut ctrl,
        mut ev,
    } = world_with(early(), &otg());
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    s.run(ctrl.start(&s, &mut ev)).unwrap();
    assert_eq!(
        s.run_within(us(50), ctrl.set_role(&s, Role::Host, &mut ev)),
        None
    );
    assert!(s.mmio().read(GCTL).is_set(Gctl::CORESOFTRESET));
    assert_eq!(s.mmio().read(GEVNTSIZ).get(Gevntsiz::SIZE), 0);
    assert_eq!(ctrl.role(), None);
    assert_eq!(ctrl.switching_to(), Some(Role::Host));
    assert_eq!(ctrl.state(), State::Initializing);
    assert!(ctrl.gadget(s.mmio(), s.alloc(2048, 64)).is_err());
    assert_eq!(ctrl.host_started_checked(), Err(Invalid::WrongRole.into()));
    assert_eq!(ctrl.exit_checked(&s), Err(Invalid::WrongRole.into()));
    assert_eq!(
        s.run(ctrl.init(&s, &mut ev)),
        Err(Invalid::WrongRole.into())
    );
    assert_eq!(s.run(ctrl.soft_reset(&s)), Err(Invalid::WrongRole.into()));
    assert_eq!(
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)),
        Err(Invalid::WrongRole.into())
    );
    let before = s.now();
    assert!(matches!(
        s.run(ctrl.set_role(&s, Role::Host, &mut ev)),
        Ok(RoleChange::Host(_))
    ));
    assert!(s.now().since(before) >= fast().mode_switch);
    assert!(!s.mmio().read(GCTL).is_set(Gctl::CORESOFTRESET));
    assert_eq!(ctrl.role(), Some(Role::Host));
    ctrl.host_started_checked().unwrap();

    assert_eq!(
        s.run_within(
            fast().mode_switch + us(8),
            ctrl.set_role(&s, Role::Device, &mut ev)
        ),
        None
    );
    assert_eq!(ctrl.role(), None);
    assert_eq!(ctrl.switching_to(), Some(Role::Device));
    assert_eq!(ctrl.state(), State::Initializing);
    assert!(!s.mmio().read(DCTL).is_set(Dctl::CSFTRST));
    assert!(s.mmio().read(GEVNTSIZ).is_set(Gevntsiz::INTMASK));
    let resets = s.with_device(|m, _| m.stats.soft_resets);
    assert_eq!(
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)),
        Ok(RoleChange::Device)
    );
    assert_eq!(s.with_device(|m, _| m.stats.soft_resets), resets);
    assert_eq!(s.mmio().read(GEVNTSIZ).get(Gevntsiz::SIZE), ev.len());
    assert_eq!(ctrl.state(), State::Device);
    assert_eq!(ctrl.switching_to(), None);
    ctrl.exit_checked(&s).unwrap();
}

#[test]
fn active_roles_must_halt_before_cleanup_or_reset() {
    let World {
        sim: s,
        mut ctrl,
        mut ev,
    } = world_with(ModelConfig::default(), &otg());
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    s.run(ctrl.start(&s, &mut ev)).unwrap();
    let mut dev = ctrl.gadget(s.mmio(), s.alloc(2048, 64)).unwrap();
    assert_eq!(s.run_within(us(10), dev.connect(&s, &mut ev)), None);
    assert!(s.mmio().read(DSTS).is_set(Dsts::DEVCTRLHLT));
    assert!(s.mmio().read(DCTL).is_set(Dctl::RUN_STOP));
    assert_eq!(
        s.run(ctrl.set_role(&s, Role::Host, &mut ev)),
        Err(Invalid::TransferInFlight.into())
    );
    s.run(dev.connect(&s, &mut ev)).unwrap();
    assert_eq!(ctrl.exit_checked(&s), Err(Invalid::TransferInFlight.into()));
    assert_eq!(
        s.run(ctrl.init(&s, &mut ev)),
        Err(Invalid::TransferInFlight.into())
    );
    assert_eq!(ctrl.state(), State::Device);
    assert_eq!(s.mmio().read(GEVNTSIZ).get(Gevntsiz::SIZE), ev.len());
    s.run(dev.disconnect(&s, &mut ev, &mut |_| {})).unwrap();
    s.run(ctrl.set_role(&s, Role::Host, &mut ev)).unwrap();
    let op = port::caplength(s.mmio().read32(port::CAPLENGTH));
    s.mmio().write32(op, 1);
    assert_eq!(
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)),
        Err(Invalid::TransferInFlight.into())
    );
    assert_eq!(ctrl.state(), State::Host);
    let x =
        xhci::Controller::new(ctrl.xhci_window(), xhci::Config::new(xhci::Quirks::NONE)).unwrap();
    s.run(x.halt(&s)).unwrap();
    ctrl.exit_checked(&s).unwrap();
}

#[test]
fn cancelled_host_suspend_blocks_owner_changes() {
    let World {
        sim: s,
        mut ctrl,
        mut ev,
    } = world_with(ModelConfig::default(), &otg());
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    s.run(ctrl.set_role(&s, Role::Host, &mut ev)).unwrap();
    ctrl.host_started_checked().unwrap();
    assert_eq!(s.run_within(us(1), ctrl.suspend_host(&s)), None);
    assert!(ctrl.suspending_host());
    assert_eq!(ctrl.resume_host(&s), Err(Invalid::WrongRole.into()));
    assert_eq!(ctrl.host_started_checked(), Err(Invalid::WrongRole.into()));
    assert_eq!(ctrl.exit_checked(&s), Err(Invalid::WrongRole.into()));
    assert_eq!(
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)),
        Err(Invalid::WrongRole.into())
    );
    s.run(ctrl.suspend_host(&s)).unwrap();
    assert!(!ctrl.suspending_host());
    assert_eq!(ctrl.state(), State::HostSuspended);
    ctrl.resume_host(&s).unwrap();
    assert_eq!(ctrl.state(), State::Host);
    ctrl.exit_checked(&s).unwrap();
}

#[test]
fn reset_timeout_revokes_handoff_until_external_recovery() {
    let World {
        sim: s,
        mut ctrl,
        mut ev,
    } = world_with(ModelConfig::default(), &otg());
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    s.run(ctrl.set_role(&s, Role::Host, &mut ev)).unwrap();
    s.with_device(|m, _| m.inject(Inject::SoftResetStuck));
    assert!(s.run(ctrl.set_role(&s, Role::Device, &mut ev)).is_err());
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(ctrl.role(), None);
    assert_eq!(
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)),
        Err(Invalid::WrongRole.into())
    );
    assert!(ctrl.gadget(s.mmio(), s.alloc(2048, 64)).is_err());
    s.with_device(|m, _| *m = Dwc3Model::new(ModelConfig::default()));
    ctrl.after_reset(&s);
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    assert_eq!(s.run(ctrl.start(&s, &mut ev)), Ok(RoleChange::Device));
}

#[test]
fn dropped_stores_and_a_non_switchable_port_have_distinct_results() {
    let s = Sim::new(Dwc3Model::new(ModelConfig::default()), DMA_BASE);
    let mut ev = EventBuffer::new(
        Faulty::new(
            s.mmio(),
            DropWrites {
                offset: GEVNTSIZ.offset,
            },
        ),
        s.alloc(256, 64),
        1,
    )
    .unwrap();
    assert_eq!(ev.program(), Err(Fault::Protocol.into()));
    let mut ev = EventBuffer::new(s.mmio(), s.alloc(256, 64), 1).unwrap();
    let mut ctrl = Controller::new(
        Faulty::new(
            s.mmio(),
            DropWrites {
                offset: GCTL.offset,
            },
        ),
        otg(),
    )
    .unwrap();
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    assert_eq!(s.run(ctrl.start(&s, &mut ev)), Err(Fault::Protocol.into()));
    assert_eq!(ctrl.state(), State::Failed);
    for switchable in [true, false] {
        let s = Sim::new(Dwc3Model::new(ModelConfig::default()), DMA_BASE);
        let offset = port::caplength(s.mmio().read32(port::CAPLENGTH)) + port::PORTSC_BASE;
        let fixed = Stuck {
            offset,
            mask: u64::from(port::PORT_POWER),
            value: u64::from(port::PORT_POWER),
        };
        let ppc = Stuck {
            offset: port::HCCPARAMS1,
            mask: u64::from(port::PPC),
            value: if switchable { u64::from(port::PPC) } else { 0 },
        };
        let mut ctrl = Controller::new(Faulty::new(s.mmio(), (fixed, ppc)), otg()).unwrap();
        let mut ev = EventBuffer::new(s.mmio(), s.alloc(256, 64), 1).unwrap();
        s.run(ctrl.init(&s, &mut ev)).unwrap();
        let change = s.run(ctrl.set_role(&s, Role::Host, &mut ev));
        if switchable {
            assert_eq!(change, Err(Fault::Protocol.into()));
            assert_eq!(ctrl.role(), None);
        } else {
            let RoleChange::Host(h) = change.unwrap() else {
                panic!()
            };
            assert_eq!(h.ports_powered_off, 1);
        }
    }
}

proptest! {
    #[test]
    fn handoff_matches_xhci_port_discipline(status:u32) {
        prop_assert_eq!(port::power_off(status),xhci::regs::Portsc(status).neutral().0&!port::PORT_POWER);
    }
}

#[test]
fn bounded_capabilities_and_removed_protocol_counts() {
    for words in [
        &[(0x10, 0x2000_0000)][..],
        &[(0x10, 0x1fff_0000), (0x7ffc, 0x0300_0002)],
        &[(0x10, 0x0040_0000), (0x100, 0x0200_0002), (0x108, u32::MAX)],
    ] {
        assert_eq!(count_ports(&PresetMmio(words)), None);
    }
    let mut cfg = ModelConfig::default();
    cfg.hwparams[0] = (cfg.hwparams[0] & !3) | 1;
    let s = Sim::new(Dwc3Model::new(cfg), DMA_BASE);
    let plan = Removal::after(u64::MAX);
    let c = Controller::new(Faulty::new(s.mmio(), &plan), Config::new(Properties::LINUX)).unwrap();
    assert_eq!(c.detected().usb3_ports, 1);
    for k in 0..plan.accesses() {
        let removed = Removal::after(k);
        let c = Controller::new(
            Faulty::new(s.mmio(), &removed),
            Config::new(Properties::LINUX),
        );
        assert_eq!(c.err(), Some(Error::Gone));
    }
    println!("host protocol {} accesses", plan.accesses());
}

#[test]
fn surprise_removal_at_every_role_handoff_access() {
    fn exercise(k: u64) -> u64 {
        let s = Sim::new(Dwc3Model::new(early()), DMA_BASE);
        let plan = Removal::after(k);
        let m = Faulty::new(s.mmio(), &plan);
        let result = s
            .run_within(ms(20), async {
                let mut ctrl = Controller::new(&m, otg())?;
                let mut ev = EventBuffer::new(&m, s.alloc(256, 64), 1)?;
                ctrl.init(&s, &mut ev).await?;
                ctrl.start(&s, &mut ev).await?;
                ctrl.set_role(&s, Role::Host, &mut ev).await?;
                ctrl.host_started_checked()?;
                ctrl.suspend_host(&s).await?;
                ctrl.resume_host(&s)?;
                ctrl.set_role(&s, Role::Device, &mut ev).await?;
                ctrl.exit_checked(&s)
            })
            .expect("bounded");
        if k < plan.accesses() {
            assert_eq!(result, Err(Error::Gone), "at {k}");
        } else {
            result.unwrap();
        }
        plan.accesses()
    }
    let n = exercise(u64::MAX);
    for k in 0..=n {
        exercise(k);
    }
    println!("role handoff {n} accesses");
}

/// `exit_dwc3_host_exit()`: the phone's glue waits 200 ms after the host
/// is gone, before anything else touches the core.
#[test]
fn leaving_host_waits_for_the_settling_time_without_touching_the_core() {
    for settle in [us(0), ms(200)] {
        let mut cfg = otg();
        cfg.timeouts.host_exit = settle;
        let World {
            sim: s,
            mut ctrl,
            mut ev,
        } = world_with(ModelConfig::default(), &cfg);
        s.run(ctrl.init(&s, &mut ev)).unwrap();
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)).unwrap();
        // Into host: no wait.
        let t = s.now();
        s.run(ctrl.set_role(&s, Role::Host, &mut ev)).unwrap();
        assert!(s.now().since(t) < ms(200));
        ctrl.host_started_checked().unwrap();
        let gctl = s.mmio().read(GCTL);
        let t = s.now();
        if !settle.is_zero() {
            // Dropped inside the delay: still a host, and a retry works.
            let part = s.run_within(ms(150), ctrl.set_role(&s, Role::Device, &mut ev));
            assert_eq!(part, None);
            assert_eq!(ctrl.state(), State::Host);
            assert_eq!(s.mmio().read(GCTL), gctl);
        }
        let again = s.now();
        s.run(ctrl.set_role(&s, Role::Device, &mut ev)).unwrap();
        assert!(s.now().since(again) >= settle);
        assert!(!settle.is_zero() || s.now().since(t) < ms(200));
        assert_eq!(ctrl.state(), State::Device);
    }
}

/// `dwc3@a600000` of `infiniti-24831.dts`.
#[test]
fn the_phone_runs_both_roles_and_never_sleeps_the_link() {
    use dwc3::regs::{DCFG, Dcfg};
    let mut cfg = Config::SM8850;
    assert_eq!(cfg.timeouts.host_exit, ms(200));
    cfg.timeouts = fast();
    let model = ModelConfig {
        snpsid: 0x3331_0000,
        ver_number: rev::DWC31_190A,
        ..ModelConfig::default()
    };
    let World {
        sim: s,
        mut ctrl,
        mut ev,
    } = world_with(model, &cfg);
    s.run(ctrl.init(&s, &mut ev)).unwrap();
    assert!(s.mmio().read(GCTL).is_set(Gctl::DSBLCLKGTNG));
    // No `role-switch-default-mode`: device first.
    assert_eq!(s.run(ctrl.start(&s, &mut ev)), Ok(RoleChange::Device));
    assert!(!s.mmio().read(DCFG).is_set(Dcfg::LPM_CAP));
    let Ok(RoleChange::Host(x)) = s.run(ctrl.set_role(&s, Role::Host, &mut ev)) else {
        panic!()
    };
    assert_eq!(x.num_hc_interrupters, 3);
    assert!(x.props.contains(dwc3::ctrl::XhciProps::USB2_LPM_DISABLE));
}
