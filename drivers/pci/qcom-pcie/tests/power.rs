//! Link power, speed, hand-over, interrupts and recovery.
mod common;
use common::*;
use hw::PciConfig;
use pci::{ConfigSpace, regs as c};
use qcom_pcie::{
    Bus, Error, Fault, Invalid, LinkSpeed, LinkState, Performance, State, Wait, regs::parf,
};
use qcom_pcie_model::{ECAM, Fault as Inject, ModelConfig, PARF, PortModel, resources};

type B<'a> = Bus<'a, hw::Window<sim::SimMmio<PortModel>>>;
const ALL: LinkState = LinkState(u8::MAX);

/// Link control and L1 substate control of the endpoint.
fn endpoint(host: &mut Host) -> (u16, u32, u16) {
    let bus = host.bus().unwrap();
    let cfg = bus.function(B::ENDPOINT);
    let exp = cfg.find_capability(c::PCI_CAP_ID_EXP).unwrap();
    let sub = hw::pci::find_ext_capability(&cfg, c::PCI_EXT_CAP_ID_L1SS).unwrap();
    (
        exp.read16(&cfg, c::PCI_EXP_LNKCTL) & 3,
        sub.read32(&cfg, c::PCI_L1SS_CTL1),
        exp.read16(&cfg, c::PCI_EXP_DEVCTL2) & c::PCI_EXP_DEVCTL2_LTR_EN,
    )
}

#[test]
fn both_ends_agree_on_link_power() {
    let (s, mut host) = running(&config(), ModelConfig::default());
    let state = host.set_link_power(ALL).unwrap();
    assert!(state.contains(LinkState::L1 | LinkState::L1SS | LinkState::L0S));
    let want = 0x4000_0000 | (150 << 16) | 15;
    let (aspm, sub, ltr) = endpoint(&mut host);
    assert_eq!((aspm, sub), (3, want));
    assert_ne!(ltr, 0);
    s.with_device(|m, _| {
        assert_eq!(m.peek(ECAM, 0x80) & 3, 3);
        assert_eq!(m.peek(ECAM, 0x1f8), want);
        assert!(m.enter_l1());
    });
    // Substates need L1.
    assert_eq!(
        host.set_link_power(LinkState::L1SS).unwrap(),
        LinkState::NONE
    );
    assert_eq!(endpoint(&mut host), (0, want & !15, 0));
    clean(&s);
}
#[test]
fn clients_keep_the_link_out_of_l1() {
    let (s, mut host) = running(&short(), ModelConfig::default());
    host.set_link_power(ALL).unwrap();
    s.with_device(|m, _| assert!(m.enter_l1()));
    bounded(&s, host.block_l1(&s, 4)).unwrap();
    bounded(&s, host.block_l1(&s, 9)).unwrap();
    assert!(host.ltssm().unwrap().active());
    assert_eq!(endpoint(&mut host).0, 1);
    s.with_device(|m, _| assert!(!m.enter_l1()));
    host.unblock_l1(4).unwrap();
    s.with_device(|m, _| assert!(!m.enter_l1()));
    host.unblock_l1(9).unwrap();
    assert_eq!(endpoint(&mut host).0, 3);
    s.with_device(|m, _| assert!(m.enter_l1()));
    assert_eq!(
        bounded(&s, host.block_l1(&s, 32)),
        Err(Invalid::Client.into())
    );
    // A stuck link gives the hold back.
    s.with_device(|m, _| m.inject(Inject::Idle));
    assert!(matches!(
        bounded(&s, host.block_l1(&s, 0)),
        Err(Error::Timeout {
            waiting_for: Wait::Active,
            ..
        })
    ));
    s.with_device(|m, _| assert_eq!(m.peek(PARF, parf::PM_CTRL.offset), 0));
    assert_eq!(endpoint(&mut host).0, 3);
    clean(&s);
}
#[test]
fn speed_changes_raise_the_level_first() {
    let (s, mut host) = running(&short(), ModelConfig::default());
    host.set_link_power(ALL).unwrap();
    let mut op = resources(&s);
    for speed in [LinkSpeed::Gt2_5, LinkSpeed::Gt8, LinkSpeed::Gt5] {
        s.with_device(|m, _| assert!(m.enter_l0s()));
        bounded(&s, host.set_speed(&s, &mut op, speed)).unwrap();
        assert_eq!(host.status().unwrap().speed, Some(speed));
        assert_eq!(host.performance(), Some(Performance::Link(speed)));
        assert_eq!(endpoint(&mut host).0, 3);
    }
    assert_eq!(
        bounded(&s, host.set_speed(&s, &mut op, LinkSpeed::Gt16)),
        Err(Invalid::Link.into())
    );
    clean(&s);
}
#[test]
fn a_link_that_keeps_its_speed_stays_usable() {
    let (s, mut host) = running(&short(), ModelConfig::default());
    let mut op = resources(&s);
    s.with_device(|m, _| m.inject(Inject::Keep));
    assert_eq!(
        bounded(&s, host.set_speed(&s, &mut op, LinkSpeed::Gt5)),
        Err(Fault::Speed { speed: 3 }.into())
    );
    assert_eq!(host.state(), State::Running);
    assert_eq!(host.performance(), Some(Performance::Link(LinkSpeed::Gt8)));
    s.with_device(|m, _| m.clear());
    bounded(&s, host.set_speed(&s, &mut op, LinkSpeed::Gt5)).unwrap();
    clean(&s);
}
#[test]
fn hand_over_and_back_keeps_the_link() {
    let (s, mut host) = running(&config(), ModelConfig::default());
    host.set_link_power(ALL).unwrap();
    let mut op = resources(&s);
    bounded(&s, host.hand_over(&s, &mut op, true)).unwrap();
    assert_eq!(host.state(), State::Handed);
    assert_eq!(host.status().err(), Some(Invalid::State.into()));
    let level = Performance::Handover(LinkSpeed::Gt8);
    assert_eq!(level.levels(), [1, 4]);
    s.with_device(|m, _| {
        assert_eq!(m.level(), level);
        assert_eq!(m.peek(PARF, parf::L1SS_TIMER.offset), 0x8001_86a0);
    });
    bounded(&s, host.take_back(&s, &mut op)).unwrap();
    assert!(host.status().unwrap().active);
    s.with_device(|m, _| {
        assert_eq!(m.level(), Performance::Link(LinkSpeed::Gt8));
        assert_eq!(m.peek(PARF, parf::L1SS_TIMER.offset), 0);
        assert_eq!(m.trainings(), 1);
    });
    // Without sleep the timer stays off. Stop works from there too.
    bounded(&s, host.hand_over(&s, &mut op, false)).unwrap();
    s.with_device(|m, _| assert_eq!(m.peek(PARF, parf::L1SS_TIMER.offset), 0));
    bounded(&s, host.stop(&s, &mut op)).unwrap();
    s.with_device(|m, _| assert!(m.idle()));
    clean(&s);
}
#[test]
fn a_link_lost_during_hand_over_is_found() {
    let (s, mut host) = running(&short(), ModelConfig::default());
    let mut op = resources(&s);
    bounded(&s, host.hand_over(&s, &mut op, true)).unwrap();
    s.with_device(|m, _| m.link_down());
    assert_eq!(
        bounded(&s, host.take_back(&s, &mut op)),
        Err(Fault::Down.into())
    );
    bounded(&s, host.recover(&s, &mut op)).unwrap();
    assert!(host.status().unwrap().active);
    clean(&s);
}
#[test]
fn interrupts_are_acknowledged_once() {
    let (s, mut host) = running(&short(), ModelConfig::default());
    let irq = host.irq_handle();
    assert_eq!(irq.take(), Ok(None));
    s.with_device(|m, _| m.raise(1 << 15 | 1 << 9 | 1 << 13));
    assert!(s.irq_asserted());
    let got = irq.take().unwrap().unwrap();
    assert!(got.error() && got.idle() && !got.link_down());
    assert!(!s.irq_asserted());
    s.with_device(|m, _| m.link_down());
    assert!(irq.take().unwrap().unwrap().link_down());
    assert_eq!(host.status().err(), Some(Fault::Down.into()));
    assert_eq!(host.set_link_power(ALL), Err(Fault::Down.into()));
    bounded(&s, host.recover(&s, &mut resources(&s))).unwrap();
    assert!(host.bus().unwrap().read32(B::ENDPOINT, 0) != u32::MAX);
    clean(&s);
}
#[test]
fn an_endpoint_that_ignores_turn_off_is_reported_and_powered_off() {
    let (s, mut host) = running(&short(), ModelConfig::default());
    s.with_device(|m, _| m.inject(Inject::TurnOff));
    assert!(matches!(
        bounded(&s, host.stop(&s, &mut resources(&s))),
        Err(Error::Timeout {
            waiting_for: Wait::L2,
            ..
        })
    ));
    s.with_device(|m, _| assert!(m.idle()));
    clean(&s);
}
