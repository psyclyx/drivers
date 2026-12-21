//! Shared regulators and railway votes.
use hw::time::us;
use proptest::prelude::*;
use qcom_rpm_regulator::{
    Controller, Error,
    Generation::{Pmic4, Pmic5},
    Invalid, Key, Mode, Parameters as P, Request, Scope, State, Threshold, Type,
};
use qcom_rpm_regulator_model::{Model, SWITCHER};
use regulator::LinearRange;
use rpm::Set::{Active, Sleep};
use sim::{DMA_BASE, FlatRegs, Sim};
type Rail = Controller<3>;
fn world() -> (Sim<FlatRegs>, Rail, Model) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Rail::new(SWITCHER),
        Model::new(SWITCHER),
    )
}
#[test]
fn keyspace() {
    for (i, k) in Key::ALL.into_iter().enumerate() {
        assert_eq!(k as usize, i);
        assert!(!Key::ALL[..i].iter().any(|other| other.code() == k.code()));
    }
    assert_eq!(Key::Enable.code(), 0x6e65_7773);
    assert_eq!(Key::Voltage.code(), 0x7675);
    assert_eq!(Key::Level.code(), 0x6c76_6c76);
    assert!(!Key::Voltage.accepts(Type::Switch, 0));
    assert!(!Key::Voltage.accepts(Type::Ncp, 1 << 27));
    assert!(Key::PinMode.accepts(Type::Switch, 31));
    assert!(Key::Headroom.accepts(Type::Ncp, 128));
    assert!(!Key::Corner.accepts(Type::Smps, 7));
}
#[test]
fn modes() {
    let load = |generation, ua| {
        P::EMPTY
            .load(Type::Ldo(generation), ua, 10_000)
            .unwrap()
            .get(Key::LdoMode)
            .unwrap()
    };
    assert_eq!((load(Pmic4, 9999), load(Pmic4, 10000)), (0, 1));
    assert_eq!((load(Pmic5, 9999), load(Pmic5, 10000)), (4, 7));
    let table = [
        Threshold {
            min_ua: 0,
            mode: Mode::Standby,
        },
        Threshold {
            min_ua: 1000,
            mode: Mode::Idle,
        },
        Threshold {
            min_ua: 5000,
            mode: Mode::Normal,
        },
        Threshold {
            min_ua: 25000,
            mode: Mode::Fast,
        },
    ];
    for (i, &code) in [2, 4, 6, 7].iter().enumerate() {
        let bob = |g| {
            P::EMPTY
                .bob_load(g, table[i].min_ua, &table)
                .unwrap()
                .get(Key::BobMode)
        };
        assert_eq!(bob(Pmic4), Some(i as u32));
        assert_eq!(bob(Pmic5), Some(code));
    }
    assert!(P::EMPTY.bob_load(Pmic4, 1, &[table[2], table[1]]).is_err());
    let high = P::EMPTY.mode(Type::Smps, Mode::Normal, 100_500).unwrap();
    assert_eq!(high.get(Key::Current), Some(101));
    assert_eq!(
        high.mode(Type::Smps, Mode::Idle, 100_500)
            .unwrap()
            .get(Key::Current),
        Some(100)
    );
}
#[test]
fn selection_and_settling() {
    let (s, mut rail, mut fw) = world();
    let ranges = [LinearRange::new(800_000, 2, 16, 50000)];
    let on = P::EMPTY.enabled(true);
    assert!(on.voltage(Type::Smps, &ranges, 800_001, 849_999).is_err());
    let p = on.voltage(Type::Smps, &ranges, 800_001, 900_000).unwrap();
    rail.stage(0, Some(Request::both(p))).unwrap();
    let t = s.now();
    s.run(rail.start(&mut fw, &s)).unwrap();
    assert_eq!(s.now().since(t), us(80));
    assert_eq!(fw.value(Sleep, Key::Voltage), Some(850_000));
    assert_eq!(fw.backend.sent.len(), 1);
    let next = on
        .voltage(Type::Smps, &ranges, 1_100_000, 1_200_000)
        .unwrap();
    let t = s.now();
    s.run(rail.set(&mut fw, &s, 1, Request::both(next)))
        .unwrap();
    assert_eq!(s.now().since(t), us(50));
    assert_eq!(fw.backend.sent[1].values.len(), 1);
    assert_eq!(fw.value(Active, Key::Voltage), Some(1_100_000));
    s.run(rail.remove(&mut fw, &s, 1)).unwrap();
    assert_eq!(fw.value(Active, Key::Voltage), Some(850_000));
    s.run(rail.stop(&mut fw, &s)).unwrap();
    assert_eq!(fw.value(Sleep, Key::Enable), None);
    assert_eq!(rail.client(0), Ok(None));
}
fn req(scope: Scope, level: u32) -> Request {
    Request {
        scope,
        params: P::EMPTY.with(Type::Smps, Key::Level, level).unwrap(),
    }
}
#[test]
fn sleep_split() {
    let (s, mut rail, mut fw) = world();
    s.run(rail.start(&mut fw, &s)).unwrap();
    for (idx, scope, level, active, sleep) in [
        (0, Scope::Active, 384, 384, 0),
        (1, Scope::Both, 64, 384, 64),
        (2, Scope::Sleep, 128, 384, 128),
        (1, Scope::Both, 384, 384, 384),
        (1, Scope::Both, 96, 384, 128),
    ] {
        s.run(rail.set(&mut fw, &s, idx, req(scope, level)))
            .unwrap();
        assert_eq!(fw.value(Active, Key::Level), Some(active));
        assert_eq!(fw.value(Sleep, Key::Level), Some(sleep));
    }
    s.run(rail.remove(&mut fw, &s, 0)).unwrap();
    assert_eq!(fw.value(Active, Key::Level), Some(96));
    assert_eq!(fw.value(Sleep, Key::Level), Some(128));
    let n = fw.backend.sent.len();
    s.run(rail.set(&mut fw, &s, 2, req(Scope::Sleep, 128)))
        .unwrap();
    assert_eq!(fw.backend.sent.len(), n);
}
#[test]
fn recovery() {
    let (s, mut rail, mut fw) = world();
    s.run(rail.start(&mut fw, &s)).unwrap();
    fw.backend.fail = Some((1, hw::Kind::Gone));
    assert_eq!(
        s.run(rail.set(&mut fw, &s, 0, req(Scope::Active, 256))),
        Err(Error::Gone)
    );
    assert_eq!(rail.state(), State::Failed);
    assert_eq!(rail.client(0), Ok(None));
    assert_eq!(fw.value(Active, Key::Level), Some(256));
    s.run(rail.restore(&mut fw, &s)).unwrap();
    assert_eq!(fw.value(Active, Key::Level), None);
    assert_eq!(rail.state(), State::Running);
    s.run(rail.set(&mut fw, &s, 0, req(Scope::Both, 384)))
        .unwrap();
    fw = Model::new(SWITCHER);
    s.run(rail.restore(&mut fw, &s)).unwrap();
    assert_eq!(fw.value(Sleep, Key::Level), Some(384));
}
#[test]
fn reject_before_sending() {
    let (s, mut rail, mut fw) = world();
    let high = Request::both(P::EMPTY.load(Type::Smps, 6_000_000, 0).unwrap());
    s.run(rail.start(&mut fw, &s)).unwrap();
    s.run(rail.set(&mut fw, &s, 0, high)).unwrap();
    assert_eq!(
        s.run(rail.set(&mut fw, &s, 1, high)),
        Err(Error::Invalid(Invalid::Load))
    );
    assert!(
        s.run(rail.set(
            &mut fw,
            &s,
            1,
            Request::both(P::EMPTY.mode(Type::Ldo(Pmic5), Mode::Idle, 0).unwrap())
        ))
        .is_err()
    );
    assert!(s.run(rail.remove(&mut fw, &s, 3)).is_err());
    assert_eq!(rail.state(), State::Running);
    assert_eq!(fw.backend.sent.len(), 1);
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut rail = Rail::new(SWITCHER);
    let mut fw = Model::new(SWITCHER);
    {
        let f = rail.start(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = rail.set(&mut fw, &h, 0, req(Scope::Active, 384));
        hw::testing::assert_send(&f);
        println!("set {}", size_of_val(&f));
    }
    {
        let f = rail.restore(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = rail.stop(&mut fw, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn aggregation(a in 0u32..4096,b in 0u32..4096){
let p=|n:u32|P::EMPTY.with(Type::Smps,Key::Current,n).unwrap().with(Type::Smps,Key::Voltage,n).unwrap().with(Type::Smps,Key::PinEnable,n&15).unwrap().with(Type::Smps,Key::Frequency,n&31).unwrap();
let pair=p(a).aggregate(Type::Smps,&p(b)).unwrap();
prop_assert_eq!(pair,p(b).aggregate(Type::Smps,&p(a)).unwrap());
prop_assert_eq!(pair.get(Key::Current),Some(a+b));
prop_assert_eq!(pair.get(Key::Voltage),Some(a.max(b)));
prop_assert_eq!(pair.get(Key::PinEnable),Some((a|b)&15));
prop_assert_eq!(pair.get(Key::Frequency),Some((a&31).min(b&31)));
}
}

/// The peer may have processed an RPC even though its ACK never arrived.
struct HoldAck(Model);
impl rpm::Rpm for HoldAck {
    type Error = hw::Kind;
    async fn vote<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        set: rpm::Set,
        rail: rpm::Resource,
        values: &[rpm::Vote],
    ) -> Result<(), Self::Error> {
        self.0.vote(h, set, rail, values).await?;
        core::future::pending().await
    }
}

#[test]
fn cancelled_after_delivery() {
    use core::{
        pin::pin,
        task::{Context, Waker},
    };
    let (s, mut rail, mut fw) = world();
    s.run(rail.start(&mut fw, &s)).unwrap();
    let mut ack = HoldAck(fw);
    {
        let mut pending = pin!(rail.set(&mut ack, &s, 1, req(Scope::Active, 320)));
        assert!(
            pending
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert_eq!(ack.0.value(Active, Key::Level), Some(320));
    assert_eq!(rail.state(), State::Changing);
    s.run(rail.restore(&mut ack.0, &s)).unwrap();
    assert_eq!(ack.0.value(Active, Key::Level), None);
}

#[test]
fn level_ports() {
    use regulator::Level;
    let (s, mut rail, mut fw) = world();
    s.run(rail.start(&mut fw, &s)).unwrap();
    s.run(rail.port(0, Scope::Both, false).level(&mut fw, &s, 128))
        .unwrap();
    s.run(rail.port(1, Scope::Active, false).level(&mut fw, &s, 384))
        .unwrap();
    s.run(rail.port(2, Scope::Both, true).level(&mut fw, &s, 48))
        .unwrap();
    assert_eq!(fw.value(Active, Key::Level), Some(384));
    assert_eq!(fw.value(Sleep, Key::Level), Some(128));
    assert_eq!(fw.value(Sleep, Key::FloorLevel), Some(48));
    s.run(rail.port(1, Scope::Active, false).level(&mut fw, &s, 0))
        .unwrap();
    assert_eq!(fw.value(Active, Key::Level), Some(128));
}

#[test]
fn retain_disabled_level() {
    use regulator::{Level, Standby};
    let (s, mut rail, mut fw) = world();
    s.run(rail.start(&mut fw, &s)).unwrap();
    s.run(rail.port(0, Scope::Both, false).level(&mut fw, &s, 128))
        .unwrap();
    s.run(rail.port(1, Scope::Both, true).level(&mut fw, &s, 192))
        .unwrap();
    s.run(rail.port(1, Scope::Both, true).standby(&mut fw, &s, 16))
        .unwrap();
    for set in [Active, Sleep] {
        assert_eq!(fw.value(set, Key::Level), Some(128));
        assert_eq!(fw.value(set, Key::FloorLevel), Some(16));
        assert_eq!(fw.value(set, Key::Enable), Some(1));
    }
    s.run(rail.port(0, Scope::Both, false).level(&mut fw, &s, 0))
        .unwrap();
    assert_eq!(fw.value(Active, Key::Enable), Some(0));
    assert_eq!(fw.value(Active, Key::FloorLevel), Some(16));
    s.run(rail.port(1, Scope::Both, true).level(&mut fw, &s, 0))
        .unwrap();
    assert_eq!(fw.value(Active, Key::FloorLevel), None);
}

#[test]
fn ldo_preset_enables_voltage_and_mode_in_one_message() {
    use regulator::Level;
    let cfg = qcom_rpm_regulator::Config {
        ty: Type::Ldo(Pmic5),
        resource: rpm::Resource::new(*b"ldoa", 3),
        ..SWITCHER
    };
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut rail = Rail::new(cfg);
    let mut fw = Model::new(cfg);
    s.run(rail.start(&mut fw, &s)).unwrap();
    let level = |uv, load| {
        P::EMPTY
            .with(cfg.ty, Key::Voltage, uv)
            .unwrap()
            .load(cfg.ty, load, 15_000)
            .unwrap()
    };
    let levels = [level(1_600_000, 12_000), level(1_800_000, 20_000)];
    let mut client = rail.preset(2, Scope::Both, &levels).unwrap();
    s.run(client.level(&mut fw, &s, 1)).unwrap();
    assert_eq!(fw.backend.sent.len(), 1);
    assert_eq!(fw.backend.sent[0].values.len(), 3);
    for key in [Key::Enable, Key::Voltage, Key::LdoMode] {
        assert_eq!(fw.value(Sleep, key), levels[0].enabled(true).get(key));
    }
    s.run(client.level(&mut fw, &s, 2)).unwrap();
    assert_eq!(fw.backend.sent[1].values.len(), 2);
    assert_eq!(fw.value(Active, Key::LdoMode), Some(7));
    assert_eq!(fw.value(Active, Key::Voltage), Some(1_800_000));
    s.run(client.level(&mut fw, &s, 0)).unwrap();
    assert_eq!(rail.client(2), Ok(None));
    assert_eq!(fw.value(Active, Key::Enable), None);
}
#[test]
fn invalid_preset_table_and_level_do_not_touch_the_service() {
    use regulator::Level;
    let (s, mut rail, mut fw) = world();
    s.run(rail.start(&mut fw, &s)).unwrap();
    let ldo = P::EMPTY.load(Type::Ldo(Pmic5), 1, 10).unwrap();
    assert_eq!(
        rail.preset(0, Scope::Both, &[]).err(),
        Some(Error::Invalid(Invalid::Preset))
    );
    assert_eq!(
        rail.preset(3, Scope::Both, &[P::EMPTY]).err(),
        Some(Error::Invalid(Invalid::Client))
    );
    assert_eq!(
        rail.preset(0, Scope::Both, &[P::EMPTY, ldo]).err(),
        Some(Error::Invalid(Invalid::Parameter(Key::LdoMode)))
    );
    assert_eq!(
        rail.preset(0, Scope::Active, &[P::EMPTY.enabled(false)])
            .err(),
        Some(Error::Invalid(Invalid::Parameter(Key::Enable)))
    );
    let mut client = rail.preset(0, Scope::Active, &[P::EMPTY]).unwrap();
    for invalid in [2, u16::MAX] {
        assert_eq!(
            s.run(client.level(&mut fw, &s, invalid)),
            Err(Error::Invalid(Invalid::Preset))
        );
    }
    assert_eq!(fw.backend.sent.len(), 0);
}
#[test]
fn preset_consumer_keeps_other_demands_on_recovery_and_release() {
    use regulator::Level;
    let (s, mut rail, mut fw) = world();
    let kept = P::EMPTY.load(Type::Smps, 50_000, 0).unwrap().enabled(true);
    rail.stage(1, Some(Request::both(kept))).unwrap();
    s.run(rail.start(&mut fw, &s)).unwrap();
    let levels = [P::EMPTY.load(Type::Smps, 1, 0).unwrap()];
    fw.backend.fail = Some((2, hw::Kind::Gone));
    let mut client = rail.preset(2, Scope::Active, &levels).unwrap();
    assert_eq!(s.run(client.level(&mut fw, &s, 1)), Err(Error::Gone));
    assert_eq!(fw.value(Active, Key::Current), Some(51));
    assert_eq!(rail.client(2), Ok(None));
    s.run(rail.restore(&mut fw, &s)).unwrap();
    assert_eq!(fw.value(Active, Key::Current), Some(50));
    let mut client = rail.preset(2, Scope::Both, &levels).unwrap();
    s.run(client.level(&mut fw, &s, 1)).unwrap();
    s.run(client.level(&mut fw, &s, 0)).unwrap();
    assert_eq!(rail.client(1), Ok(Some(Request::both(kept))));
    assert_eq!(fw.value(Sleep, Key::Current), Some(50));
}

#[test]
fn ldo_railway_recovery() {
    use regulator::{Level, Standby};
    let (s, _, _) = world();
    let cfg = qcom_rpm_regulator::Config {
        ty: Type::Ldo(Pmic5),
        resource: rpm::Resource::new(*b"rwlc", 0),
        ..SWITCHER
    };
    let mut rail = Rail::new(cfg);
    let mut fw = Model::new(cfg);
    s.run(rail.start(&mut fw, &s)).unwrap();
    s.run(rail.port(0, Scope::Both, false).level(&mut fw, &s, 128))
        .unwrap();
    s.run(rail.port(1, Scope::Active, false).level(&mut fw, &s, 512))
        .unwrap();
    s.run(rail.port(2, Scope::Both, true).standby(&mut fw, &s, 16))
        .unwrap();
    fw = Model::new(cfg);
    s.run(rail.restore(&mut fw, &s)).unwrap();
    for (set, level) in [(Active, 512), (Sleep, 128)] {
        assert_eq!(fw.value(set, Key::Level), Some(level));
        assert_eq!(fw.value(set, Key::FloorLevel), Some(16));
        assert_eq!(fw.value(set, Key::Voltage), None);
        assert_eq!(fw.value(set, Key::Enable), Some(1));
    }
    for (i, scope) in [(0, Scope::Both), (1, Scope::Active)] {
        s.run(rail.port(i, scope, false).level(&mut fw, &s, 0))
            .unwrap();
    }
    assert_eq!(fw.value(Active, Key::Level), None);
    assert_eq!(fw.value(Active, Key::Enable), Some(0));
    assert_eq!(fw.value(Sleep, Key::FloorLevel), Some(16));
}

#[test]
fn pmic5_boot_and_running_modes() {
    let (s, _, _) = world();
    for (ty, key, init) in [
        (Type::Ldo(Pmic5), Key::LdoMode, 1),
        (Type::Bob(Pmic5), Key::BobMode, 3),
    ] {
        let cfg = qcom_rpm_regulator::Config { ty, ..SWITCHER };
        let mut rail = Rail::new(cfg);
        let mut fw = Model::new(cfg);
        for (i, scope, code) in [(0, Scope::Both, 0), (1, Scope::Active, init)] {
            let params = P::EMPTY.with(ty, key, code).unwrap();
            rail.stage(i, Some(Request { scope, params })).unwrap();
        }
        s.run(rail.start(&mut fw, &s)).unwrap();
        assert_eq!(fw.value(Sleep, key), Some(0));
        assert_eq!(fw.value(Active, key), Some(init));
        let running = P::EMPTY.mode(ty, Mode::Idle, 0).unwrap();
        s.run(rail.set(&mut fw, &s, 2, Request::both(running)))
            .unwrap();
        assert_eq!(fw.value(Sleep, key), Some(4));
        assert_eq!(fw.value(Active, key), Some(4));
        s.run(rail.remove(&mut fw, &s, 2)).unwrap();
        assert_eq!(fw.value(Sleep, key), Some(0));
        assert_eq!(fw.value(Active, key), Some(init));
        assert!(P::EMPTY.with(ty, key, 5).is_err());
    }
}

proptest! {
    #[test]
    fn railway_keys(gen5 in any::<bool>(), floor in any::<bool>(), a in any::<u16>(), b in any::<u16>()) {
        let ty = Type::Ldo(if gen5 { Pmic5 } else { Pmic4 });
        let (key,corner)= if floor {(Key::FloorLevel,Key::FloorCorner)} else {(Key::Level, Key::Corner)};
        let vote = |n:u16| P::EMPTY.with(ty,key,n.into()).unwrap().with(ty,corner,u32::from(n%7)).unwrap();
        let merged=vote(a).aggregate(ty,&vote(b)).unwrap();
        prop_assert_eq!(merged.get(key),Some(u32::from(a.max(b))));
        prop_assert_eq!(merged.get(corner),Some(u32::from((a%7).max(b%7))));
        prop_assert!(P::EMPTY.with(ty,Key::Current,a.into()).is_err());
    }
}

#[test]
fn active_pmic5_mode_inherits_without_sleep_override() {
    let (s, _, _) = world();
    for (ty, key) in [
        (Type::Ldo(Pmic5), Key::LdoMode),
        (Type::Bob(Pmic5), Key::BobMode),
    ] {
        let cfg = qcom_rpm_regulator::Config { ty, ..SWITCHER };
        let mut rail = Rail::new(cfg);
        let mut fw = Model::new(cfg);
        let params = P::EMPTY.mode(ty, Mode::Normal, 0).unwrap();
        assert_eq!(
            params.aggregate(Type::Smps, &P::EMPTY),
            Err(Error::Invalid(Invalid::Parameter(key)))
        );
        rail.stage(
            0,
            Some(Request {
                scope: Scope::Active,
                params,
            }),
        )
        .unwrap();
        s.run(rail.start(&mut fw, &s)).unwrap();
        assert_eq!(fw.value(Sleep, key), params.get(key));
        let boot = P::EMPTY.with(ty, key, 0).unwrap();
        s.run(rail.set(&mut fw, &s, 1, Request::both(boot)))
            .unwrap();
        assert_eq!(fw.value(Sleep, key), Some(0));
        s.run(rail.remove(&mut fw, &s, 1)).unwrap();
        assert_eq!(fw.value(Sleep, key), params.get(key));
    }
}

fn supply(uv: u32) -> Request {
    Request::both(
        P::EMPTY
            .enabled(true)
            .with(Type::Smps, Key::Voltage, uv)
            .unwrap(),
    )
}

#[test]
fn interrupted_ramp_and_compensation_both_finish() {
    let (h, mut c, mut fw) = world();
    c.stage(0, Some(supply(800_000))).unwrap();
    h.run(c.start(&mut fw, &h)).unwrap();
    let start = h.now();
    assert!(
        h.run_within(us(20), c.set(&mut fw, &h, 0, supply(1_800_000)))
            .is_none()
    );
    assert_eq!(fw.value(Active, Key::Voltage), Some(1_800_000));
    let n = fw.backend.sent.len();
    assert!(h.run_within(us(90), c.restore(&mut fw, &h)).is_none());
    assert_eq!(n, fw.backend.sent.len());
    assert!(h.run_within(us(100), c.restore(&mut fw, &h)).is_none());
    assert_eq!(fw.value(Active, Key::Voltage), Some(800_000));
    assert_ne!(c.state(), State::Running);
    h.run(c.restore(&mut fw, &h)).unwrap();
    assert!(h.now().since(start) >= us(400));
    assert_eq!(c.client(0), Ok(Some(supply(800_000))));
    assert_eq!(c.state(), State::Running);
}

#[test]
fn lost_active_reply_preserves_forward_and_reverse_slew() {
    use core::pin::pin;
    use hw::exec::step;
    for (lo, hi) in [(800_000, 1_800_001), (1_800_001, 800_000)] {
        let (h, mut c, mut fw) = world();
        c.stage(0, Some(supply(lo))).unwrap();
        h.run(c.start(&mut fw, &h)).unwrap();
        let mut ack = HoldAck(fw);
        assert!(step(pin!(c.set(&mut ack, &h, 0, supply(hi)))).is_pending());
        assert_eq!(ack.0.value(Active, Key::Voltage), Some(hi));
        h.advance(us(999));
        let start = h.now();
        assert!(h.run_within(us(200), c.restore(&mut ack.0, &h)).is_none());
        assert_eq!(ack.0.value(Active, Key::Voltage), Some(hi));
        h.run(c.restore(&mut ack.0, &h)).unwrap();
        assert_eq!(ack.0.value(Active, Key::Voltage), Some(lo));
        assert_eq!(h.now().since(start), us(402));
    }
}
#[test]
fn a_sleep_failure_retains_the_live_voltage_change() {
    let (h, mut c, mut fw) = world();
    c.stage(0, Some(supply(800_000))).unwrap();
    h.run(c.start(&mut fw, &h)).unwrap();
    let mut req = supply(1_800_000);
    req.scope = Scope::Active;
    // The active request reaches firmware. The sleep override fails.
    fw.backend.fail = Some((fw.backend.sent.len() + 1, hw::Kind::Gone));
    assert_eq!(h.run(c.set(&mut fw, &h, 0, req)), Err(Error::Gone));
    assert_eq!(fw.value(Active, Key::Voltage), Some(1_800_000));
    let t = h.now();
    h.run(c.restore(&mut fw, &h)).unwrap();
    assert_eq!(fw.value(Active, Key::Voltage), Some(800_000));
    assert_eq!(h.now().since(t), us(400));
}
