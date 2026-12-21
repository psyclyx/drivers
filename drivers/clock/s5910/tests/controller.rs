//! Clock handoff, checked settings, failure and recovery.
mod common;
use clock::{Demand, Manager, Provider};
use common::*;
use hw::{Kind, time::us};
use proptest::prelude::*;
use s5910::{
    Config, Controller, Error, Fault, Invalid, Observation, Pending, Power, State, Step,
    Unsupported, regs,
};
use s5910_model::Fault as Inject;
use spmi_model::Injection;
#[test]
fn sparse_map_and_validation() {
    let (s, c, mut b) = world();
    assert_eq!(s.run(c.read(&mut b, &s, 0x200)), Ok(0x76));
    for r in [
        9,
        0x18f,
        0x195,
        0x202,
        0x208,
        0x20f,
        0x210,
        0x245,
        0x274,
        0x29b,
        u16::MAX,
    ] {
        assert_eq!(
            s.run(c.read(&mut b, &s, r)),
            Err(Invalid::Register(r).into())
        );
    }
    assert_eq!(b.log.len(), 1);
    let invalid = [
        ON[0],
        Step {
            register: 0x200,
            ..ON[1]
        },
    ];
    assert!(matches!(
        Controller::new(Config::new(SID, &invalid, &OFF)),
        Err(Error::Invalid(Invalid::Register(0x200)))
    ));
    assert_eq!(
        Config::new(16, &ON, &OFF).validate(),
        Err(Invalid::Slave(16).into())
    );
    assert_eq!(
        Config::new(1, &ON, &[]).validate(),
        Err(Invalid::Empty.into())
    );
}
#[test]
fn restart_and_shutdown() {
    let (s, mut c, mut b) = world();
    let start = s.now();
    assert_eq!(
        s.run(c.restart(&mut b, &s)),
        Ok(Observation {
            before: 0x2a,
            after: 0x12
        })
    );
    assert_eq!(s.now().since(start), us(325));
    assert_eq!(c.state(), State::On);
    assert_eq!(
        b.log
            .iter()
            .map(|(p, o, w, v)| (p.address(*o), *w, v[0]))
            .collect::<Vec<_>>(),
        [
            (0x20e, false, 0x2a),
            (0x191, true, 0xaa),
            (0x191, false, 0xaa),
            (0x20e, true, 0x12),
            (0x20e, false, 0x12),
            (0x20e, false, 0x12)
        ]
    );
    s.run(c.shutdown(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(start), us(375));
    assert_eq!(c.state(), State::Off);
    assert_eq!(page(&mut b, 2).reg(0xe), 0x2a);
    assert!(c.pending().is_none());
    c.after_reset(&s);
    assert_eq!(c.state(), State::New);
}
#[test]
fn retries_repeat_verification_without_repeating_initial_delay() {
    for (failure, n) in [
        (Injection::Write(0x91, Kind::Device), 3),
        (Injection::Read(0x91, Kind::Device), 4),
        (Injection::Ignore(0x91), 4),
    ] {
        let (s, mut c, mut b) = world();
        page(&mut b, 1).inject(Inject::Once(failure));
        let start = s.now();
        s.run(c.turn_on(&mut b, &s)).unwrap();
        assert_eq!(s.now().since(start), us(115));
        assert_eq!(page(&mut b, 1).accesses.len(), n);
        assert_eq!(page(&mut b, 1).reg(0x91), 0xaa);
    }
}
#[test]
fn locked_field_and_resume() {
    let (s, mut c, mut b) = world();
    page(&mut b, 2).inject(Inject::Locked(Some(0xe)));
    assert_eq!(
        s.run(c.turn_on(&mut b, &s)),
        Err(Fault::Mismatch {
            register: 0x20e,
            expected: 0x12,
            actual: 0x2a
        }
        .into())
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        c.pending(),
        Some(Pending {
            power: Power::On,
            index: 1
        })
    );
    assert_eq!(page(&mut b, 2).accesses.len(), 6);
    page(&mut b, 2).inject(Inject::Locked(None));
    s.run(c.resume(&mut b, &s)).unwrap();
    assert_eq!(page(&mut b, 1).accesses.len(), 2);
    assert_eq!(page(&mut b, 2).accesses.len(), 8);
    assert_eq!(s.run(c.resume(&mut b, &s)), Err(Invalid::State.into()));
}
#[test]
fn timeout_and_removal_no_replay() {
    let (s, mut c, mut b) = world();
    page(&mut b, 1).inject(Inject::Once(Injection::Read(0x91, Kind::Timeout)));
    assert_eq!(
        s.run(c.turn_on(&mut b, &s)),
        Err(Fault::Access(0x191, Kind::Timeout).into())
    );
    assert_eq!(page(&mut b, 1).accesses.len(), 2);
    page(&mut b, 2).vanish();
    assert_eq!(s.run(c.shutdown(&mut b, &s)), Err(Error::Gone));
    assert_eq!(page(&mut b, 2).accesses.len(), 1);
    assert_eq!(
        c.pending(),
        Some(Pending {
            power: Power::Off,
            index: 0
        })
    );
}
#[test]
fn cancelled_step_resumes() {
    let (s, mut c, mut b) = world();
    assert_eq!(s.run_within(us(55), c.turn_on(&mut b, &s)), None);
    assert_eq!(c.state(), State::Switching);
    assert_eq!(
        c.pending(),
        Some(Pending {
            power: Power::On,
            index: 1
        })
    );
    let start = s.now();
    s.run(c.resume(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(start), us(75));
    assert_eq!(page(&mut b, 1).accesses.len(), 2);
}
#[test]
fn shared_clock_votes() {
    let (s, _, mut b) = world();
    let mut cfg = config();
    cfg.reference_hz = core::num::NonZeroU64::new(32_000_000);
    let mut c = Controller::new(cfg).unwrap();
    let mut manager = Manager::<(), 2>::new();
    assert_eq!(
        s.run(c.request(&mut b, &s, (), Demand::Rate(0))),
        Err(Invalid::Rate.into())
    );
    assert_eq!(
        s.run(c.request(&mut b, &s, (), Demand::Rate(33_000_000))),
        Err(Unsupported::Rate(33_000_000).into())
    );
    assert_eq!(b.log.len(), 0);
    for (client, demand, n) in [
        (9, Demand::Gate, 4),
        (8, Demand::Rate(20_000_000), 4),
        (9, Demand::Off, 4),
        (8, Demand::Off, 6),
    ] {
        s.run(manager.port(&mut c, client).request(&mut b, &s, (), demand))
            .unwrap();
        assert_eq!(b.log.len(), n);
    }
    assert_eq!(c.state(), State::Off);
}
#[test]
fn manager_restores_demand_after_failure() {
    let (s, mut c, mut b) = world();
    let mut manager = Manager::<(), 1>::new();
    page(&mut b, 2).inject(Inject::Locked(Some(0x0e)));
    assert!(
        s.run(
            manager
                .port(&mut c, 1)
                .request(&mut b, &s, (), Demand::Gate)
        )
        .is_err()
    );
    assert_eq!(manager.pending(), Some(()));
    page(&mut b, 2).inject(Inject::Locked(None));
    s.run(manager.recover(&mut c, &mut b, &s)).unwrap();
    assert_eq!(c.state(), State::Off);
    assert_eq!(manager.pending(), None);
}
proptest! {
    #[test]
    fn permissions(register:u16){
        let test=[Step{register,..ON[0]}];
        prop_assert_eq!(Config::new(SID,&test,&OFF).validate().is_ok(),regs::writable(register));
        prop_assert_eq!(regs::readable(register),regs::writable(register)||register==0x200);
    }
    #[test]
    fn byte_values(value:u8){
        let (s,_,mut b)=world();
        let test=[Step{value,..ON[1]}];
        let mut c=Controller::new(Config::new(SID,&test,&OFF)).unwrap();
        s.run(c.turn_on(&mut b,&s)).unwrap();
        prop_assert_eq!(s.run(c.low_power_mode(&mut b,&s)),Ok(value));
    }
}
