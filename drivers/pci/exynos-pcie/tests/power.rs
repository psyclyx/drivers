//! L1.2 timings, client gates, PME and directed changes.
mod common;
use common::{bring_up, check_stop, config, dual, endpoint, idle, radio, world, world_with};
use exynos_pcie::{
    Config, Error, Fault, Invalid, LinkPower, Ltssm, Profile, Resource, State, Suspend,
    Unsupported, Wait,
    regs::{dbi, elbi},
};
use exynos_pcie_model::{DBI, ELBI, Fault as Inject, ModelConfig, resources};
use hw::PciId;
use pci::wire::pcie::LinkSpeed;
use pci_model::Spec;
#[test]
fn rom_width_and_generation_can_change_together_across_power_off() {
    let (s, mut h) = world_with(&dual(), ModelConfig::default());
    for (speed, width) in [
        (LinkSpeed::Gt16, 2),
        (LinkSpeed::Gt8, 3),
        (LinkSpeed::Gt8, 0),
    ] {
        assert_eq!(h.training_target(speed, width), Err(Invalid::Link.into()));
    }
    h.training_target(LinkSpeed::Gt2_5, 1).unwrap();
    bring_up(&s, &mut h);
    let first = h.status().unwrap();
    assert_eq!((first.speed, first.width), (Some(LinkSpeed::Gt2_5), 1));
    assert_eq!(
        h.training_target(LinkSpeed::Gt8, 2),
        Err(Invalid::State.into())
    );
    let lease = h.allocate_msi(0, 4).unwrap();
    s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain))
        .unwrap();
    assert_eq!(
        h.training_target(LinkSpeed::Gt8, 2),
        Err(Invalid::State.into())
    );
    s.run(h.resume(&s, &mut resources(&s))).unwrap();
    s.run(h.suspend(&s, &mut resources(&s), Suspend::PowerOff))
        .unwrap();
    h.training_target(LinkSpeed::Gt8, 2).unwrap();
    s.run(h.resume(&s, &mut resources(&s))).unwrap();
    let next = h.status().unwrap();
    assert_eq!((next.speed, next.width), (Some(LinkSpeed::Gt8), 2));
    h.release_msi(lease).unwrap();
    check_stop(&s, &mut h);
}
#[test]
fn generic_l1_negotiates_both_ends_and_independent_votes() {
    let (s, mut h) = world();
    let f = s.with_device(|m, _| m.attach(endpoint()));
    bring_up(&s, &mut h);
    h.set_link_power(LinkPower::L12).unwrap();
    s.with_device(|m, _| {
        let caps = m.downstream().caps(f);
        let c = caps.l1ss.unwrap();
        assert_eq!(m.get(DBI, dbi::L1SS_CONTROL) & 15, 15);
        assert_eq!(m.downstream().peek(f, c + 8, 4) & 15, 15);
        assert_eq!(
            m.downstream().peek(f, c + 12, 4) & 255,
            m.get(DBI, dbi::L1SS_CONTROL2) & 255
        );
        assert_ne!(m.get(DBI, dbi::DEVCTL2) & (1 << 10), 0);
        assert_ne!(
            m.downstream().peek(f, caps.exp.unwrap() + 0x28, 2) & (1 << 10),
            0
        );
        assert!(m.enter_l1());
    });
    assert_eq!(h.link(), Ok(Ltssm::L1));
    s.run(h.exit_l1(&s)).unwrap();
    assert_eq!(h.link(), Ok(Ltssm::L0));
    h.block_l1(0, true).unwrap();
    h.block_l1(31, true).unwrap();
    assert_eq!(h.block_l1(32, true), Err(Error::Invalid(Invalid::Power)));
    assert_eq!(h.link_power(), LinkPower::Off);
    h.set_link_power(LinkPower::L11).unwrap();
    h.block_l1(0, false).unwrap();
    assert_eq!(h.link_power(), LinkPower::Off);
    h.block_l1(31, false).unwrap();
    assert_eq!(h.link_power(), LinkPower::L11);
    s.with_device(|m, _| assert_eq!(m.get(DBI, dbi::L1SS_CONTROL) & 15, 10));
    h.set_link_power(LinkPower::L1).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(DBI, dbi::L1SS_CONTROL) & 15, 0);
        assert_eq!(m.get(DBI, dbi::LINK_CONTROL) & 3, 2);
    });
    h.set_link_power(LinkPower::Off).unwrap();
    check_stop(&s, &mut h);
}
#[test]
fn radio_and_modem_specific_substates() {
    for (profile, cfg) in [
        (Profile::Modem, dual()),
        (Profile::Broadcom, config()),
        (Profile::Qualcomm, config()),
    ] {
        let (s, mut h) = world_with(&Config { profile, ..cfg }, ModelConfig::default());
        let modem = profile == Profile::Modem;
        let f = s.with_device(|m, _| m.attach(if modem { endpoint() } else { radio() }));
        bring_up(&s, &mut h);
        h.set_link_power(LinkPower::L12).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.get(DBI, dbi::LINK_CONTROL) & 0x43, 0x42);
            assert_eq!(m.get(DBI, dbi::L1SS_CONTROL2) & 255, 0xa1);
            assert_eq!(m.get(DBI, dbi::L1SS_CONTROL) & 0xff0f, 0x200f);
            let pci = m.downstream();
            if modem {
                assert_eq!(pci.peek(f, 0x70c, 4) & 0x3800_0000, 0x3800_0000);
                let cap = pci.caps(f).l1ss.unwrap();
                assert_eq!(pci.peek(f, cap + 12, 4), 0xa1);
            } else {
                assert_eq!(pci.peek(f, 0xbc, 2), 0x142);
                assert_eq!(pci.peek(f, 0xd4, 2), 0x402);
                assert_eq!(pci.peek(f, 0x1b4, 4), 0x1003_1003);
                assert_eq!(pci.peek(f, 0x248, 4), 0x40a0_0a0f);
                assert_eq!(pci.peek(f, 0x24c, 4), 0xa1);
            }
        });
        h.set_link_power(LinkPower::Off).unwrap();
        check_stop(&s, &mut h);
    }
}
#[test]
fn absent_endpoint_and_missing_capability_are_distinct() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    assert_eq!(h.set_link_power(LinkPower::L1), Err(Error::Gone));
    s.with_device(|m, _| m.attach(Spec::endpoint(PciId::new(1, 2), 0)));
    assert_eq!(
        h.set_link_power(LinkPower::L1),
        Err(Error::Unsupported(Unsupported::Capability))
    );
    check_stop(&s, &mut h);
}
#[test]
fn explicit_exit_timeout_restores_hardware_control() {
    let (s, mut h) = world();
    s.with_device(|m, _| m.attach(endpoint()));
    bring_up(&s, &mut h);
    h.set_link_power(LinkPower::L1).unwrap();
    s.with_device(|m, _| {
        assert!(m.enter_l1());
        m.inject(Inject::Exit);
    });
    assert!(matches!(
        s.run(h.exit_l1(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Exit,
            ..
        })
    ));
    s.with_device(|m, _| {
        assert_eq!(m.get(ELBI, elbi::REQ_EXIT_L1), 0);
        assert_eq!(m.get(ELBI, elbi::EXIT_L1_MODE) & 1, 1);
    });
    check_stop(&s, &mut h);
}
#[test]
fn directed_speed_and_width_preserve_l1_and_cold_targets() {
    let (s, mut h) = world_with(&dual(), ModelConfig::default());
    s.with_device(|m, _| m.attach(endpoint()));
    bring_up(&s, &mut h);
    h.set_link_power(LinkPower::L12).unwrap();
    assert_eq!(
        s.run(h.change_link(&s, LinkSpeed::Gt16, 2)),
        Err(Error::Invalid(Invalid::Link))
    );
    assert_eq!(
        s.run(h.change_link(&s, LinkSpeed::Gt5, 1)),
        Err(Error::Invalid(Invalid::Link))
    );
    for (target, lanes) in [
        (LinkSpeed::Gt5, 2),
        (LinkSpeed::Gt5, 1),
        (LinkSpeed::Gt2_5, 1),
        (LinkSpeed::Gt2_5, 2),
    ] {
        s.run(h.change_link(&s, target, lanes)).unwrap();
        assert_eq!(h.status().unwrap().speed, Some(target));
        assert_eq!(h.status().unwrap().width, lanes);
        assert_eq!(h.link_power(), LinkPower::L12);
        s.with_device(|m, _| assert_eq!(m.get(DBI, dbi::LINK_CONTROL) & 3, 2));
    }
    let lease = h.allocate_msi(0, 4).unwrap();
    h.mask_msi(&lease, 7).unwrap();
    s.run(h.suspend(&s, &mut resources(&s), Suspend::PowerOff))
        .unwrap();
    assert_eq!(h.state(), State::Suspended);
    idle(&s);
    s.with_device(|m, _| assert_eq!(m.off_requests(), 1));
    s.run(h.resume(&s, &mut resources(&s))).unwrap();
    assert_eq!(h.link_power(), LinkPower::Off);
    assert_eq!(h.status().unwrap().speed, Some(LinkSpeed::Gt2_5));
    assert_eq!(h.status().unwrap().width, 2);
    s.with_device(|m, _| assert_eq!(m.get(DBI, dbi::MSI_MASK), 0xffff_fff7));
    h.release_msi(lease).unwrap();
    check_stop(&s, &mut h);
}
#[test]
fn change_timeout_can_recover_at_original_target() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    s.with_device(|m, _| m.inject(Inject::Change));
    assert!(matches!(
        s.run(h.change_link(&s, LinkSpeed::Gt5, 1)),
        Err(Error::Timeout {
            waiting_for: Wait::Change,
            ..
        })
    ));
    assert_eq!(h.state(), State::Failed);
    s.with_device(|m, _| m.clear());
    s.run(h.recover(&s, &mut resources(&s))).unwrap();
    assert_eq!(h.status().unwrap().speed, Some(LinkSpeed::Gt8));
    check_stop(&s, &mut h);
}
#[test]
fn retained_sleep_reports_link_loss_and_wake_refusal() {
    let (s, mut h) = world();
    bring_up(&s, &mut h);
    s.with_device(|m, _| m.inject(Inject::Refuse(Resource::Wake, true)));
    assert_eq!(
        s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain)),
        Err(Error::Device(Fault::Resource {
            resource: Resource::Wake,
            enable: true
        }))
    );
    check_stop(&s, &mut h);
    bring_up(&s, &mut h);
    s.run(h.suspend(&s, &mut resources(&s), Suspend::Retain))
        .unwrap();
    assert!(h.has(Resource::Wake));
    s.with_device(|m, _| m.link_down());
    assert_eq!(
        s.run(h.resume(&s, &mut resources(&s))),
        Err(Error::Device(Fault::Down))
    );
    check_stop(&s, &mut h);
}
#[test]
fn pme_and_pll_failures_keep_shutdown_bounded() {
    for (inject, wait) in [
        (Inject::Ack, Wait::Ack),
        (Inject::L2, Wait::L2),
        (Inject::PowerDown, Wait::PowerDown),
    ] {
        let (s, mut h) = world_with(&dual(), ModelConfig::default());
        bring_up(&s, &mut h);
        s.with_device(|m, _| m.inject(inject));
        let result = s.run(h.stop(&s, &mut resources(&s)));
        assert!(
            matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==wait),
            "{result:?}"
        );
        assert_eq!(h.state(), State::Failed);
        if inject == Inject::PowerDown {
            assert!(h.has(Resource::Clocks));
        } else {
            idle(&s);
        }
        s.with_device(|m, _| m.clear());
        check_stop(&s, &mut h);
    }
}
