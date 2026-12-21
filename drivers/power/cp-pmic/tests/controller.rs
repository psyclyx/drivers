//! SPMI command order, timing and partial reset recovery.
mod common;
use common::*;
use cp_pmic::{Config, Controller, Error, Fault, Invalid, Resolution, State, Step, regs};
use cp_pmic_model::{Fault as Inject, Model};
use hw::{
    Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use spmi_bitbang::Controller as Host;
use spmi_bitbang_model::Model as Wires;
use spmi_model::Injection;
#[test]
fn preflight_entire_program() {
    let invalid = [
        STEPS[0],
        Step {
            register: 0x673,
            ..STEPS[1]
        },
    ];
    assert!(matches!(
        Controller::new(Config::new(SID, OTP, &invalid)),
        Err(Error::Invalid(Invalid::Register(0x673)))
    ));
    assert_eq!(
        Config::new(16, OTP, &STEPS).validate(),
        Err(Invalid::Slave(16).into())
    );
    assert_eq!(
        Config::new(SID, 0x30d, &STEPS).validate(),
        Err(Invalid::Register(0x30d).into())
    );
    assert_eq!(
        Config::new(SID, OTP, &[]).validate(),
        Err(Invalid::Empty.into())
    );
    let (s, mut c, mut b) = world();
    assert_eq!(
        s.run(c.read(&mut b, &s, 0x67e)),
        Err(Invalid::Register(0x67e).into())
    );
    assert_eq!(s.run(c.resume(&mut b, &s)), Err(Invalid::State.into()));
    assert_eq!(
        c.resolve(&s, Resolution::Applied),
        Err(Invalid::State.into())
    );
    assert_eq!(b.log.len(), 0);
}
#[test]
fn version_and_command_order() {
    let (s, mut c, mut b) = world();
    let start = s.now();
    assert_eq!(s.run(c.otp_version(&mut b, &s)), Ok(PEER.version));
    s.run(c.warm_reset(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(start), us(360));
    assert_eq!(page(&mut b, 6).writes, [(0x678, 0x68), (0x67a, 0xf7)]);
    assert_eq!(c.state(), State::Ready);
    assert!(c.pending().is_none());
    assert_eq!(s.run(c.read(&mut b, &s, 0x678)), Ok(0x68));
}
#[test]
fn transient_reads_and_writes() {
    let (s, mut c, mut b) = world();
    let start = s.now();
    page(&mut b, 4).inject(Inject::Reject(1));
    assert_eq!(s.run(c.otp_version(&mut b, &s)), Ok(PEER.version));
    assert_eq!(s.now().since(start), ms(2));
    page(&mut b, 6).inject(Inject::Once(Injection::Write(0x7a, Kind::Device)));
    s.run(c.warm_reset(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(start), us(4360));
    assert_eq!(page(&mut b, 4).attempts, 2);
    assert_eq!(page(&mut b, 6).attempts, 3);
    assert_eq!(page(&mut b, 6).writes, [(0x678, 0x68), (0x67a, 0xf7)]);
}
#[test]
fn retry_limits_and_explicit_resolution() {
    let (s, mut c, mut b) = world();
    page(&mut b, 6).inject(Inject::Reject(2));
    assert_eq!(
        s.run(c.warm_reset(&mut b, &s)),
        Err(Fault::Access(0x678, Kind::Device).into())
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.pending().unwrap().step, STEPS[0]);
    assert_eq!(s.run(c.warm_reset(&mut b, &s)), Err(Invalid::State.into()));
    assert_eq!(s.run(c.resume(&mut b, &s)), Err(Invalid::State.into()));
    assert_eq!(page(&mut b, 6).attempts, 2);
    c.resolve(&s, Resolution::Unwritten).unwrap();
    s.run(c.resume(&mut b, &s)).unwrap();
    assert_eq!(page(&mut b, 6).writes, [(0x678, 0x68), (0x67a, 0xf7)]);
}
#[test]
fn timeouts_and_removal_never_replay() {
    let (s, mut c, mut b) = world();
    page(&mut b, 4).vanish();
    assert_eq!(s.run(c.otp_version(&mut b, &s)), Err(Error::Gone));
    assert_eq!(page(&mut b, 4).attempts, 1);
    page(&mut b, 6).inject(Inject::Once(Injection::Write(0x78, Kind::Timeout)));
    assert_eq!(
        s.run(c.warm_reset(&mut b, &s)),
        Err(Fault::Access(0x678, Kind::Timeout).into())
    );
    assert_eq!(page(&mut b, 6).attempts, 1);
    c.after_reset(&s);
    assert!(c.pending().is_none());
    page(&mut b, 6).vanish();
    assert_eq!(s.run(c.warm_reset(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn cancelled_retry_preserves_deadline_and_counter() {
    let (s, mut c, mut b) = world();
    let start = s.now();
    page(&mut b, 6).inject(Inject::Reject(3));
    assert_eq!(s.run_within(us(300), c.warm_reset(&mut b, &s)), None);
    assert_eq!(c.state(), State::Waiting);
    assert_eq!(c.pending().unwrap().deadline, Some(start + ms(2)));
    assert_eq!(
        s.run(c.resume(&mut b, &s)),
        Err(Fault::Access(0x678, Kind::Device).into())
    );
    assert_eq!(s.now().since(start), ms(2));
    assert_eq!(page(&mut b, 6).attempts, 2);
}
#[test]
fn cancelled_delay_never_reissues_a_command() {
    for (cut, step) in [(20, 0), (170, 1)] {
        let (s, mut c, mut b) = world();
        let start = s.now();
        assert_eq!(s.run_within(us(cut), c.warm_reset(&mut b, &s)), None);
        assert_eq!(c.state(), State::Settling);
        assert_eq!(c.pending().unwrap().index, step);
        assert_eq!(page(&mut b, 6).writes.len(), step + 1);
        s.run(c.resume(&mut b, &s)).unwrap();
        assert_eq!(s.now().since(start), us(360));
        assert_eq!(page(&mut b, 6).writes, [(0x678, 0x68), (0x67a, 0xf7)]);
    }
}
#[test]
fn interrupted_gpio_write_before_and_after_acknowledgement() {
    for (cut, applied) in [(20, false), (110, true)] {
        let (s, mut c, _) = world();
        let mut peer = Wires::default();
        Model::attach(&mut peer.bus, SID, PEER).unwrap();
        let mut cfg = peer.config().adapter();
        cfg.timeouts.half_period = us(1);
        let mut host = Host::new(cfg).unwrap();
        host.start(&mut peer, &s).unwrap();
        assert_eq!(
            s.run_within(us(cut), c.warm_reset(&mut host.port(&mut peer), &s)),
            None
        );
        assert_eq!(c.state(), State::Writing);
        assert_eq!(page(&mut peer.bus, 6).writes.len(), usize::from(applied));
        host.recover(&mut peer, &s).unwrap();
        assert_eq!(
            s.run(c.resume(&mut host.port(&mut peer), &s)),
            Err(Invalid::State.into())
        );
        c.resolve(
            &s,
            if applied {
                Resolution::Applied
            } else {
                Resolution::Unwritten
            },
        )
        .unwrap();
        s.run(c.resume(&mut host.port(&mut peer), &s)).unwrap();
        assert_eq!(
            page(&mut peer.bus, 6).writes,
            [(0x678, 0x68), (0x67a, 0xf7)]
        );
        assert!(peer.released());
    }
}
proptest! {
    #[test]
    fn access_permissions(r in 0x300u16..0x700){
        let test=[Step{register:r,..STEPS[0]}];
        prop_assert_eq!(Config::new(SID,OTP,&test).validate().is_ok(),regs::writable(r));
        prop_assert_eq!(Config::new(SID,r,&STEPS).validate().is_ok(),regs::readable(r));
    }
    #[test]
    fn delay_is_after_each_write(delays: [u16;2],v:[u8;2]){
        let (s,_,mut b)=world();
        let steps=[0,1].map(|i|Step{delay:us(u64::from(delays[i])),value:v[i],..STEPS[i]});
        let mut c=Controller::new(Config::new(SID,OTP,&steps)).unwrap();
        let start=s.now();
        s.run(c.warm_reset(&mut b,&s)).unwrap();
        prop_assert_eq!(s.now().since(start),steps[0].delay+steps[1].delay);
        prop_assert_eq!(&page(&mut b,6).writes,&[(0x678,v[0]),(0x67a,v[1])]);
    }
}
