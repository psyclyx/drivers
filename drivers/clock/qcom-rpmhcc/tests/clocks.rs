//! Bindings, shared resources, power sets and recovery.
use clock::{Demand, Manager, Provider};
use cmd_db::Db;
use hw::Kind;
use proptest::prelude::*;
use qcom_rpmhcc::{Clock, Controller, Error, Fault, Invalid, Output, State, Unsupported, Votes};
use qcom_rpmhcc_model::{IPA_UNIT, Model, address, database};
use rpmh::{
    Set,
    bcm::{COMMIT, VALID},
};
use sim::{DMA_BASE, FlatRegs, Sim};

fn world() -> (Sim<FlatRegs>, Controller, Model) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new();
    let t = database(&[]);
    c.start(&s, &Db::new(t.as_slice()).unwrap()).unwrap();
    (s, c, Model::default())
}
fn set(
    s: &Sim<FlatRegs>,
    c: &mut Controller,
    b: &mut Model,
    id: u16,
    d: Demand,
) -> Result<(), Error> {
    s.run_within(hw::time::ms(10), c.set(b, s, id, d))
        .expect("stalled")
}

#[test]
fn canoe_bindings() {
    let all: Vec<_> = (0..40).filter_map(|i| Output::decode(i).ok()).collect();
    assert_eq!(all.len(), 25);
    for c in Clock::ALL {
        let n = all.iter().filter(|o| o.clock == c).count();
        let want = match c {
            Clock::Xo => 4,
            Clock::Ipa => 1,
            _ => 2,
        };
        assert_eq!(n, want, "{c:?}");
    }
    let rate = |id| Output::decode(id).unwrap().rate(76_800_000);
    assert_eq!(rate(0), Some(19_200_000));
    assert_eq!(rate(27), Some(38_400_000));
    assert_eq!(rate(6), Some(76_800_000));
    assert_eq!(rate(17), Some(19_200_000));
    assert_eq!(rate(12), None);
}
#[test]
fn oscillator_has_four_users() {
    let (s, mut c, mut b) = world();
    assert_eq!(c.votes(Clock::Xo), None);
    let on = Demand::Gate;
    set(&s, &mut c, &mut b, 1, on).unwrap();
    assert!(b.on(Clock::Xo, Set::Active) && !b.on(Clock::Xo, Set::Sleep));
    set(&s, &mut c, &mut b, 27, on).unwrap();
    assert!(b.on(Clock::Xo, Set::Sleep));
    let sent = b.backend.sent.len();
    set(&s, &mut c, &mut b, 0, on).unwrap();
    assert_eq!(b.backend.sent.len(), sent, "already on");
    set(&s, &mut c, &mut b, 27, Demand::Off).unwrap();
    set(&s, &mut c, &mut b, 0, Demand::Off).unwrap();
    assert!(b.on(Clock::Xo, Set::Active) && !b.on(Clock::Xo, Set::Sleep));
    set(&s, &mut c, &mut b, 1, Demand::Off).unwrap();
    assert!(!b.on(Clock::Xo, Set::Active));
    assert!(
        b.backend.sent.last().unwrap().posted,
        "nobody waits for off"
    );
    assert_eq!(
        set(&s, &mut c, &mut b, 0, Demand::Rate(19_200_000)),
        Err(Error::Invalid(Invalid::Rate))
    );
}
#[test]
fn accelerator_rate() {
    let (s, mut c, mut b) = world();
    set(&s, &mut c, &mut b, 12, Demand::Rate(3 * IPA_UNIT + 1)).unwrap();
    let v = Votes {
        active: COMMIT | VALID | 4,
        sleep: None,
    };
    assert_eq!(c.votes(Clock::Ipa), Some(v));
    assert_eq!(b.backend.kept(Set::Sleep, address(Clock::Ipa)), None);
    set(&s, &mut c, &mut b, 12, Demand::Off).unwrap();
    assert_eq!(b.backend.active(address(Clock::Ipa)), Some(COMMIT));
}
#[test]
fn database_decides() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new();
    let t = database(&[Clock::C9a]);
    c.start(&s, &Db::new(t.as_slice()).unwrap()).unwrap();
    let mut b = Model::default();
    let gone = Error::Unsupported(Unsupported::Absent(Clock::C9a));
    assert_eq!(set(&s, &mut c, &mut b, 31, Demand::Gate), Err(gone));
    assert_eq!(
        set(&s, &mut c, &mut b, 15, Demand::Gate),
        Err(Error::Invalid(Invalid::Id(15)))
    );
    let t = database(&[Clock::Xo]);
    assert_eq!(
        Controller::new().start(&s, &Db::new(t.as_slice()).unwrap()),
        Err(Error::Unsupported(Unsupported::Absent(Clock::Xo)))
    );
}
#[test]
fn failure_and_restore() {
    let (s, mut c, mut b) = world();
    set(&s, &mut c, &mut b, 6, Demand::Gate).unwrap();
    // The sleep vote gets through, the active one does not.
    b.backend.fail = Some((b.backend.sent.len() + 1, Kind::Timeout));
    assert_eq!(
        set(&s, &mut c, &mut b, 8, Demand::Gate),
        Err(Error::Device(Fault::Rpmh(Kind::Timeout)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.requested(8), Ok(Demand::Off));
    assert!(b.on(Clock::C2a, Set::Sleep));
    assert_eq!(
        set(&s, &mut c, &mut b, 6, Demand::Off),
        Err(Error::Invalid(Invalid::State))
    );
    s.run_within(hw::time::ms(10), c.restore(&mut b, &s))
        .unwrap()
        .unwrap();
    assert!(!b.on(Clock::C2a, Set::Sleep) && !b.on(Clock::C2a, Set::Active));
    assert!(b.on(Clock::C1a, Set::Active));
    assert_eq!(
        b.backend.active(address(Clock::Xo)),
        None,
        "never asked for"
    );
}
#[test]
fn shared_binding() {
    let (s, mut c, mut b) = world();
    let mut users = Manager::<u16, 4>::new();
    let mut ask = |c: &mut Controller, who, d| {
        s.run_within(
            hw::time::ms(10),
            users.port(c, who).request(&mut b, &s, 12, d),
        )
        .unwrap()
        .unwrap();
        b.backend.active(address(Clock::Ipa)).unwrap() & 0x3fff
    };
    assert_eq!(ask(&mut c, 0, Demand::Rate(2 * IPA_UNIT)), 2);
    assert_eq!(ask(&mut c, 1, Demand::Rate(5 * IPA_UNIT)), 5);
    assert_eq!(ask(&mut c, 1, Demand::Off), 2);
    assert_eq!(ask(&mut c, 0, Demand::Off), 0);
}
proptest! {
    /// A clock runs exactly while one of its users wants it.
    #[test]
    fn users(ops in prop::collection::vec((0u16..33, any::<bool>()), 0..60)) {
        let (s, mut c, mut b) = world();
        let mut want = [false; 33];
        for (id, on) in ops {
            let d = if on { Demand::Gate } else { Demand::Off };
            if set(&s, &mut c, &mut b, id, d).is_ok() {
                want[usize::from(id)] = on;
            }
        }
        for clock in Clock::ALL {
            let any = |ao: bool| (0..33u16).any(|i| want[usize::from(i)]
                && Output::decode(i).is_ok_and(|o| o.clock == clock && (ao || !o.active_only)));
            prop_assert_eq!(b.on(clock, Set::Active), any(true));
            if !clock.scales() {
                prop_assert_eq!(b.on(clock, Set::Sleep), any(false));
            }
        }
    }
}
