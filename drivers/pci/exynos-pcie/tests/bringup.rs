//! Calibration, training retries, power and provider failure paths.
mod common;
use common::{MSI, bring_up, check_stop, config, dual, idle, world, world_with};
use exynos_pcie::{
    Config, Error, Fault, Flags, Invalid, Ltssm, Msi, Profile, Program, Resource, State,
    Unsupported, Wait,
    regs::{dbi, elbi, ia, pcs, pma, sysreg},
};
use exynos_pcie_model::{DBI, ELBI, Fault as Inject, IA, ModelConfig, PCS, PMA, SYSREG, resources};
use hw::{
    BusAddr,
    time::{ms, us},
};
use pci::wire::pcie::LinkSpeed;

#[test]
fn attach_and_park_unused_port() {
    let (s, mut host) = world();
    assert_eq!(s.records().len(), 0);
    assert_eq!(host.state(), State::Attached);
    assert!(matches!(host.bus(), Err(Error::Invalid(Invalid::State))));
    s.run(host.park(&s, &mut resources(&s))).unwrap();
    idle(&s);
    assert_eq!(host.state(), State::Stopped);
    bring_up(&s, &mut host);
    assert_eq!(host.status().unwrap().width, 1);
    assert_eq!(host.status().unwrap().speed, Some(LinkSpeed::Gt8));
    assert_eq!(host.link(), Ok(Ltssm::L0));
    assert_eq!(host.history(0).unwrap().link, Ltssm::L0);
    assert_eq!(host.history(1).unwrap().link, Ltssm(2));
    assert_eq!(host.history(32), Err(Error::Invalid(Invalid::Index)));
    assert!(host.has(Resource::PerstReleased));
    assert_eq!(
        s.run(host.start(&s, &mut resources(&s))),
        Err(Error::Invalid(Invalid::State))
    );
    check_stop(&s, &mut host);
    check_stop(&s, &mut host);
}

#[test]
fn dual_phy_uses_physical_width_and_32_bit_path() {
    let cfg = Config {
        profile: Profile::Modem,
        width: 1,
        flags: Flags::COHERENT,
        ..dual()
    };
    let (s, mut host) = world_with(&cfg, ModelConfig::default());
    bring_up(&s, &mut host);
    assert_eq!(host.status().unwrap().width, 1);
    s.with_device(|m, _| {
        assert_eq!(m.get(DBI, dbi::HEADER), 1);
        assert_eq!(m.get(DBI, dbi::ID), 0xecec_144d);
        assert_eq!(m.get(DBI, dbi::CLASS), 0x0604);
        assert_eq!(m.get(DBI, dbi::PIN), 1);
        assert_eq!(m.get(DBI, dbi::MISC) & 1, 0);
        assert_eq!(m.get(DBI, dbi::COHERENCY), 0x1010_1010);
        assert_eq!(m.get(SYSREG, sysreg::SHARE_DUAL), 3);
        assert_eq!(m.get(DBI, dbi::SHADOW_BAR0), 0);
        assert_eq!(m.get(ELBI, elbi::TRANSFER_PENDING), 0);
        assert_eq!(m.get(PCS, pcs::POWER), 0x3_00d5);
        for lane in 0..2 {
            assert_eq!(m.get(PMA, pma::LANE_1CA4.at(lane, 4096)), 0x81);
            assert_eq!(m.get(PMA, pma::DONE.at(lane, 4096)), 128);
        }
    });
    check_stop(&s, &mut host);
}

#[test]
fn single_lane_profiles_and_program_loading() {
    let image = Program {
        words: &[0x1111, 0x2222, 0x3333, 0x4444],
        timer: 11,
        elbi: 0x2000,
        pma: 0x8000,
        local: 0x1000,
    };
    for profile in [Profile::Broadcom, Profile::Qualcomm, Profile::Samsung] {
        let cfg = Config {
            profile,
            de_emphasis: Some(27),
            program: Some(image),
            ..config()
        };
        let (s, mut host) = world_with(&cfg, ModelConfig::default());
        bring_up(&s, &mut host);
        s.with_device(|m, _| {
            assert_eq!(m.get(IA, ia::PMA), image.pma);
            assert_eq!(m.get(IA, ia::CONTROL), 1);
            assert_eq!(m.get(IA, ia::PROGRAM.at(3, 4)), 0x4444);
            for i in 0..9 {
                assert_eq!(m.get(PCS, pcs::EMPHASIS.at(i, 4)), 27 << 12);
            }
            match profile {
                Profile::Broadcom => {
                    assert_eq!(m.get(PCS, pcs::TIMER3), 0x700);
                    assert_eq!(m.get(PCS, pcs::L1_EXIT), 0x0160_0202);
                    assert_eq!(m.get(PMA, pma::DCC), 2);
                }
                Profile::Qualcomm => assert_eq!(m.get(PMA, pma::PRE), 8),
                Profile::Samsung => assert_eq!(m.get(PCS, pcs::XO), 0x3d),
                _ => unreachable!(),
            }
        });
        check_stop(&s, &mut host);
    }
}
#[test]
fn attach_rejects_bad_link_and_power_settings() {
    let mut c = config();
    c.width = 2;
    assert_eq!(c.validate(), Err(Error::Invalid(Invalid::Link)));
    c = dual();
    c.de_emphasis = Some(4);
    assert_eq!(c.validate(), Err(Error::Invalid(Invalid::Tuning)));
    c = config();
    c.primary = c.last;
    assert_eq!(c.validate(), Err(Error::Invalid(Invalid::Bus)));
    c = config();
    c.retries.attempts = 0;
    assert_eq!(c.validate(), Err(Error::Invalid(Invalid::Link)));
    c = config();
    c.program = Some(Program {
        words: &[1],
        timer: 1,
        elbi: 0,
        pma: 0,
        local: 0,
    });
    assert_eq!(c.validate(), Err(Error::Invalid(Invalid::Program)));
    c = config();
    c.msi = Some(Msi {
        address: BusAddr(1 << 32),
        ..MSI
    });
    assert_eq!(c.validate(), Err(Error::Invalid(Invalid::Msi)));
}

#[test]
fn receiver_row_and_monitor_cleanup() {
    let (s, mut host) = world_with(&dual(), ModelConfig::default());
    bring_up(&s, &mut host);
    let mut row = [0; 5];
    for lane in 0..2 {
        s.run(host.eye(&s, lane, 64, 126, &mut row)).unwrap();
        assert_eq!(row, [0; 5]);
        s.run(host.eye(&s, lane, 0, 0, &mut row)).unwrap();
        assert_eq!(row, [16383, 16300, 16200, 16100, 16000]);
    }
    for (lane, phase, level) in [(2, 32, 0), (0, 128, 0), (0, 127, 252)] {
        assert_eq!(
            s.run(host.eye(&s, lane, phase, level, &mut row)),
            Err(Error::Invalid(Invalid::Eye))
        );
    }
    s.with_device(|m, _| m.inject(Inject::Eye));
    assert!(matches!(
        s.run(host.eye(&s, 1, 8, 90, &mut row)),
        Err(Error::Timeout {
            waiting_for: Wait::Eye,
            ..
        })
    ));
    s.with_device(|m, _| assert_eq!(m.get(PMA, pma::RX_ENABLE.at(1, 4096)), 0));
    assert_eq!(host.state(), State::Running);
    check_stop(&s, &mut host);
}
#[test]
fn retry_training_and_allow_downgrade_only_on_last_attempt() {
    for (fault, attempts, speed) in [
        (Inject::Training(1), 2, LinkSpeed::Gt8),
        (Inject::Downgrade(2), 3, LinkSpeed::Gt8),
        (Inject::Downgrade(3), 3, LinkSpeed::Gt2_5),
    ] {
        let (s, mut host) = world();
        s.with_device(|m, _| m.inject(fault));
        bring_up(&s, &mut host);
        s.with_device(|m, _| assert_eq!(m.attempts(), attempts));
        assert_eq!(host.status().unwrap().speed, Some(speed));
        check_stop(&s, &mut host);
    }
    let (s, mut host) = world_with(
        &Config {
            flags: Flags::REQUIRE_TARGET,
            ..config()
        },
        ModelConfig {
            speed: LinkSpeed::Gt5,
            ..ModelConfig::default()
        },
    );
    assert_eq!(
        s.run(host.start(&s, &mut resources(&s))),
        Err(Error::Device(Fault::Downgrade { speed: 2, width: 1 }))
    );
    assert_eq!(host.state(), State::Failed);
    idle(&s);
    check_stop(&s, &mut host);
}
#[test]
fn bounded_calibration_training_and_unwind() {
    for (fault, wait) in [
        (Inject::Reference, Wait::Reference),
        (Inject::Pll, Wait::Pll),
        (Inject::Cdr, Wait::Cdr),
        (Inject::Offset, Wait::Offset),
        (Inject::Training(10), Wait::Link),
    ] {
        let (s, mut host) = world();
        s.with_device(|m, _| m.inject(fault));
        let result = s
            .run_within(ms(5), host.start(&s, &mut resources(&s)))
            .unwrap();
        assert!(
            matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==wait),
            "{result:?}"
        );
        idle(&s);
        check_stop(&s, &mut host);
    }
}
#[test]
fn root_header_and_protection_faults() {
    for fault in [Inject::Header, Inject::Protect] {
        let (s, mut host) = world();
        s.with_device(|m, _| m.inject(fault));
        let result = s.run(host.start(&s, &mut resources(&s)));
        match fault {
            Inject::Header => assert_eq!(
                result,
                Err(Error::Unsupported(Unsupported::Bridge { header: 0 }))
            ),
            _ => assert!(matches!(result, Err(Error::Device(Fault::Readback { .. })))),
        }
        idle(&s);
    }
}
#[test]
fn every_acquisition_refusal_is_unwound_and_every_release_is_retryable() {
    use Resource as R;
    for resource in [
        R::Domain,
        R::Bypass,
        R::Clocks,
        R::Active,
        R::Performance,
        R::Access,
        R::Pins,
        R::Endpoint,
        R::PhyClocks,
        R::Override,
        R::PerstReleased,
        R::Irq,
    ] {
        let (s, mut host) = world();
        s.with_device(|m, _| m.inject(Inject::Refuse(resource, true)));
        assert_eq!(
            s.run(host.start(&s, &mut resources(&s))),
            Err(Error::Device(Fault::Resource {
                resource,
                enable: true
            }))
        );
        idle(&s);
        check_stop(&s, &mut host);
        bring_up(&s, &mut host);
        s.with_device(|m, _| m.inject(Inject::Refuse(resource, false)));
        assert_eq!(
            s.run(host.stop(&s, &mut resources(&s))),
            Err(Error::Device(Fault::Resource {
                resource,
                enable: false
            }))
        );
        assert!(host.has(resource));
        check_stop(&s, &mut host);
    }
}
#[test]
fn cancellation_and_removed_controller_release() {
    let (s, mut host) = world();
    assert!(
        s.run_within(us(125), host.start(&s, &mut resources(&s)))
            .is_none()
    );
    check_stop(&s, &mut host);
    bring_up(&s, &mut host);
    s.with_device(|m, _| m.vanish());
    assert_eq!(host.status(), Err(Error::Gone));
    s.run(host.release_removed(&s, &mut resources(&s))).unwrap();
    idle(&s);
}
