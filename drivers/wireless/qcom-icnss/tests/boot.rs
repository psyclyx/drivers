//! Registration, startup ordering, memory grants and failure unwind.
mod common;
use common::*;
use hw::time::us;
use qcom_icnss::{
    Boot, Controller, DMS, Error, Fault, Invalid, Permissions, Plan, Profile, Rail, Resource,
    State, Unsupported, Wait,
};
use qcom_icnss_model::{Fault as Inject, ModelConfig, WLAN};
use qmi::code;
use qmi::wlfw::{self, Diagnostic, Indication, Mode, Region, Regions, id};

#[test]
fn vendor_startup_waits_for_shared_memory_before_activation() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(c.start(&mut m, &s, WLAN, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(c.state(), State::Booting);
    assert!(c.powered());
    assert!(s.now().since(hw::Instant::ZERO) >= us(10));
    assert_eq!(c.assignments(), 2);
    assert!(c.regions()[0].secure);
    assert!(!c.regions()[1].secure);
    assert!(c.notifications().msa_ready);
    assert_eq!(c.notifications().hang.unwrap().length, 16);
    assert_eq!(c.identity().unwrap().board, Some(11));
    assert_eq!(c.identity().unwrap().revision, Some(0x0102_0304));
    assert_eq!(c.identity().unwrap().build.unwrap().bytes(), b"wl-test");
    assert_eq!(c.features().current, Some(1));
    assert!(m.ids().eq([
        id::IND_REGISTER,
        id::MSA_INFO,
        id::MSA_READY,
        id::CAP,
        id::DYNAMIC_FEATURE_MASK
    ]));
    assert_eq!(
        s.run(c.wait_ready(&mut m, &s, &mut async |r, on| p.change(r, on)))
            .unwrap(),
        Boot::Ready
    );
    assert_eq!(p.held.len(), 2);
    assert!(!c.powered());
    assert_eq!(c.state(), State::Ready);
    assert!(p.held.iter().all(|r| matches!(r, Resource::Assignment(_))));
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn invalid_peer_storage_and_policy_are_rejected_before_io() {
    let (s, mut m, _) = world();
    let mut tx = [0; wlfw::MAX_CONFIG];
    let mut rx = [0; 346];
    let mut cfg = config();
    assert!(matches!(
        Controller::<4>::new(&mut tx[..100], &mut rx, cfg),
        Err(Error::Invalid(Invalid::Space))
    ));
    assert!(matches!(
        Controller::<4>::new(&mut tx, &mut rx[..128], cfg),
        Err(Error::Invalid(Invalid::Space))
    ));
    cfg.msa.base += 1;
    assert!(matches!(
        Controller::<4>::new(&mut tx, &mut rx, cfg),
        Err(Error::Invalid(Invalid::Memory))
    ));
    cfg = config();
    cfg.power.rails[0].as_mut().unwrap().voltage = Some((12, 5));
    assert!(matches!(
        Controller::<4>::new(&mut tx, &mut rx, cfg),
        Err(Error::Invalid(Invalid::Plan))
    ));
    let mut c = Controller::<4>::new(&mut tx, &mut rx, config()).unwrap();
    let bad = qrtr::Server {
        service: DMS,
        ..WLAN
    };
    assert_eq!(
        s.run(c.start(&mut m, &s, bad, &mut accept)),
        Err(Invalid::Peer.into())
    );
    assert_eq!(m.operations(), 0);
}

#[test]
fn validate_all_regions_before_first_grant() {
    let valid = Region {
        address: MSA.base,
        size: 0x2000,
        secure: false,
    };
    for bad in [
        Region {
            address: MSA.base - 0x1000,
            ..valid
        },
        Region {
            address: MSA.base + 0x1000,
            ..valid
        },
        Region {
            address: MSA.base + 0xf000,
            ..valid
        },
        Region {
            address: u64::MAX - 0xfff,
            ..valid
        },
        Region {
            address: MSA.base + 0x2001,
            ..valid
        },
        Region { size: 0, ..valid },
    ] {
        let (s, mut m, mut p) = world_with(ModelConfig {
            regions: Some(Regions::new(&[valid, bad]).unwrap()),
            ..ModelConfig::default()
        });
        let mut work = Work::new();
        let mut c = work.controller(&config());
        assert_eq!(
            s.run(ready(&mut c, &s, &mut m, &mut p)),
            Err(Fault::Regions.into())
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(p.actions, []);
        assert!(!m.shared_ready);
    }
}

#[test]
fn second_assignment_failure_rolls_back_the_first() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    let key = Resource::Assignment(Region {
        address: MSA.base + 0x8000,
        size: 0x8000,
        secure: false,
    });
    p.fail = Some((key, true));
    assert_eq!(
        s.run(ready(&mut c, &s, &mut m, &mut p)),
        Err(Fault::Resource(key).into())
    );
    assert_eq!(p.actions.len(), 2);
    assert_eq!(p.held, []);
    assert_eq!(c.assignments(), 0);
    assert!(!m.shared_ready);
}

#[test]
fn failed_reset_release_is_retryable_and_does_not_double_release() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    let first = Resource::Assignment(c.regions()[0]);
    p.fail = Some((first, false));
    c.removed(&s);
    assert_eq!(
        s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on))),
        Err(Fault::Resource(first).into())
    );
    assert_eq!(c.assignments(), 1);
    assert_eq!(p.held, [first]);
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn regulator_failure_unwinds_in_reverse_and_pins_shared_ranges() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    p.fail = Some((Resource::Reference(0), true));
    assert_eq!(
        s.run(ready(&mut c, &s, &mut m, &mut p)),
        Err(Fault::Resource(Resource::Reference(0)).into())
    );
    assert_eq!(
        &p.actions[2..],
        &[
            (Resource::Sequencer, true),
            (Resource::Voltage(Rail::CxMx, 700_000, 820_000), true),
            (Resource::Load(Rail::CxMx, 4000), true),
            (Resource::Supply(Rail::CxMx), true),
            (Resource::Supply(Rail::Rfa), true),
            (Resource::Supply(Rail::Rfa), false),
            (Resource::Supply(Rail::CxMx), false),
            (Resource::Load(Rail::CxMx, 4000), false),
            (Resource::Voltage(Rail::CxMx, 700_000, 820_000), false),
            (Resource::Sequencer, false),
        ]
    );
    assert_eq!(p.held.len(), 2);
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
}
#[test]
fn retained_session_is_safe_only_with_fixed_permissions() {
    for fixed in [false, true] {
        let (s, mut m, mut p) = world_with(ModelConfig {
            status: wlfw::status::ALREADY_REGISTERED | wlfw::status::FW_READY,
            ..ModelConfig::default()
        });
        let mut work = Work::new();
        let mut cfg = config();
        if fixed {
            cfg.msa.permissions = Permissions::Fixed;
        }
        let mut c = work.controller(&cfg);
        let result = s.run(ready(&mut c, &s, &mut m, &mut p));
        if fixed {
            result.unwrap();
            assert!(c.retained());
            assert!(c.identity().is_none());
        } else {
            assert_eq!(result, Err(Unsupported::Retained.into()));
        }
        assert_eq!(p.actions, []);
        assert!(m.ids().eq([id::IND_REGISTER]));
    }
}
#[test]
fn late_ready_and_invalid_hang_offset() {
    let (s, mut m, mut p) = world_with(ModelConfig {
        ready: false,
        diagnostic: Diagnostic {
            offset: Some(u32::MAX),
            length: Some(2),
        },
        ..ModelConfig::default()
    });
    let mut work = Work::new();
    let mut c = work.controller(&config());
    assert!(matches!(
        s.run(ready(&mut c, &s, &mut m, &mut p)),
        Err(Error::Timeout {
            waiting_for: Wait::Firmware,
            ..
        })
    ));
    assert!(c.notifications().hang.is_none());
    assert!(c.powered());
    m.notify(Indication::Ready);
    assert_eq!(
        s.run(c.wait_ready(&mut m, &s, &mut async |r, on| p.change(r, on))),
        Ok(Boot::Ready)
    );
}
#[test]
fn optional_host_cap_unsupported_preserves_mainline_boot() {
    let (s, mut m, mut p) = world();
    m.inject(id::HOST_CAP, Inject::Reject(code::NOT_SUPPORTED));
    let mut work = Work::new();
    let mut cfg = config();
    cfg.profile = Profile::ATH10K;
    let mut c = work.controller(&cfg);
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    assert!(m.ids().eq([
        id::IND_REGISTER,
        id::HOST_CAP,
        id::MSA_INFO,
        id::MSA_READY,
        id::CAP
    ]));
    assert_eq!(p.actions.len(), 2);
}

#[test]
fn cancelled_start_during_settle_retains_only_committed_resources() {
    let (s, mut m, mut p) = world_with(ModelConfig {
        status: wlfw::status::FW_READY,
        ..ModelConfig::default()
    });
    let mut work = Work::new();
    let mut cfg = config();
    cfg.msa.permissions = Permissions::Fixed;
    let mut c = work.controller(&cfg);
    s.run(ready(&mut c, &s, &mut m, &mut p)).unwrap();
    cancel(c.enable(
        &mut m,
        &s,
        &mut async |r, on| p.change(r, on),
        &CONFIG,
        Mode::Mission,
    ));
    assert_eq!(
        p.held,
        [
            Resource::Sequencer,
            Resource::Voltage(Rail::CxMx, 700_000, 820_000),
            Resource::Load(Rail::CxMx, 4000)
        ]
    );
    assert_eq!(c.state(), State::Enabling);
    s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
    assert_eq!(c.state(), State::Ready);
    assert!(m.ids().eq([id::IND_REGISTER]));
}
#[test]
fn always_on_keeps_rail_group_until_remote_reset() {
    let (s, mut m, mut p) = world();
    let mut work = Work::new();
    let mut cfg = config();
    cfg.power = Plan {
        always_on: true,
        ..plan()
    };
    let mut c = work.controller(&cfg);
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    assert!(c.powered());
    s.run(c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert!(c.powered());
    assert!(p.held.contains(&Resource::Reference(0)));
    s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
        .unwrap();
    assert_eq!(p.held, []);
}
#[test]
fn reported_one_chain_suppresses_second_chain_supply() {
    let (s, mut m, mut p) = world_with(ModelConfig {
        chains: Some(1),
        ..ModelConfig::default()
    });
    let mut cfg = config();
    cfg.power.rails[Rail::Chain1 as usize] = Some(qcom_icnss::Vote::SWITCH);
    cfg.power.rails[Rail::Chain0 as usize] = Some(qcom_icnss::Vote::SWITCH);
    let mut work = Work::new();
    let mut c = work.controller(&cfg);
    s.run(bring_up(&mut c, &s, &mut m, &mut p)).unwrap();
    assert!(p.held.contains(&Resource::Supply(Rail::Chain0)));
    assert!(
        !p.actions
            .iter()
            .any(|(r, _)| *r == Resource::Supply(Rail::Chain1))
    );
}
