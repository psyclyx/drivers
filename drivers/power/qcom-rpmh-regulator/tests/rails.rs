//! Corners, voltages, modes, power sets and recovery.
use cmd_db::Db;
use hw::Kind as HwKind;
use proptest::prelude::*;
use qcom_rpmh_regulator::{
    Bound, Class, Controller, Error, Fault, Invalid, Kind, Mode, Rail, Scope, State, Unsupported,
    Vrm,
    rail::{ENABLE, HEADROOM, MODE, VOLTAGE},
    sm8850::{self, RAILS},
};
use qcom_rpmh_regulator_model::{CORNERS, Model, database};
use regulator::{
    Level,
    demand::{Consumer, Demand},
};
use rpmh::Set;
use sim::{DMA_BASE, FlatRegs, Sim};

const N: usize = 4;
struct World {
    s: Sim<FlatRegs>,
    b: Model,
    c: Controller<N>,
    name: &'static str,
}
fn with(rail: Rail) -> World {
    let t = database();
    let db = Db::new(t.as_slice()).unwrap();
    World {
        s: Sim::new(FlatRegs::new(0), DMA_BASE),
        b: Model::default(),
        c: Controller::new(Bound::new(rail, &db).unwrap()),
        name: rail.name,
    }
}
fn world(name: &str) -> World {
    with(sm8850::rail(name).unwrap())
}
impl World {
    fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
        s.run_within(hw::time::ms(10), f).expect("stalled")
    }
    fn level(&mut self, client: u8, scope: Scope, l: u16) -> Result<(), Error> {
        let mut p = self.c.port(client, scope)?;
        Self::run(&self.s, p.level(&mut self.b, &self.s, l))
    }
    fn demand(&mut self, client: u8, scope: Scope, d: Demand) -> Result<(), Error> {
        let mut p = self.c.port(client, scope)?;
        Self::run(&self.s, p.demand(&mut self.b, &self.s, d))
    }
    fn restore(&mut self) -> Result<(), Error> {
        Self::run(&self.s, self.c.restore(&mut self.b, &self.s))
    }
    fn reg(&self, r: usize, set: Set) -> Option<u32> {
        self.b.register(self.name, r, set)
    }
}
fn volts(min: u32, max: u32) -> Demand {
    Demand {
        enabled: true,
        voltage: Some((min, max)),
        load_ua: None,
    }
}

#[test]
fn phone_table() {
    let t = database();
    let db = Db::new(t.as_slice()).unwrap();
    assert_eq!(RAILS.len(), 83);
    for (i, r) in RAILS.into_iter().enumerate() {
        assert!(!RAILS[..i].iter().any(|o| o.name == r.name), "{}", r.name);
        assert!(Bound::new(r, &db).unwrap().can_disable(), "{}", r.name);
    }
    let absent = Rail::new("L9Z_E0", Kind::Xob);
    assert_eq!(
        Bound::new(absent, &db).err(),
        Some(Error::Unsupported(Unsupported::Absent))
    );
    let wrong = Rail::new("cx.lvl", Kind::Xob);
    assert_eq!(
        Bound::new(wrong, &db).err(),
        Some(Error::Unsupported(Unsupported::Accelerator))
    );
    let mut v = Vrm::new(1_000_000, 900_000, 950_000);
    for _ in 0..2 {
        let bad = Rail::new("L1D_E0", Kind::Vrm(v));
        assert_eq!(
            Bound::new(bad, &db).err(),
            Some(Error::Invalid(Invalid::Config))
        );
        // Thick gate LDOs know no automatic mode.
        v = Vrm::new(900_000, 1_000_000, 950_000).modes(
            Class::Ldo5,
            Mode::Low,
            Mode::Auto,
            1,
            Mode::Low,
        );
    }
}
#[test]
fn corners() {
    let mut w = world("cx.lvl");
    World::run(&w.s, w.c.start(&mut w.b, &w.s)).unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(7), "held at 384 from boot");
    w.level(0, Scope::Both, 64).unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(4));
    assert_eq!(w.reg(0, Set::Sleep), None, "sleep follows active");
    // 100 is no corner of this rail.
    w.level(1, Scope::Active, 100).unwrap();
    assert_eq!(
        (w.reg(0, Set::Active), w.reg(0, Set::Sleep)),
        (Some(5), Some(4))
    );
    w.level(0, Scope::Both, 0).unwrap();
    assert_eq!(
        (w.reg(0, Set::Active), w.reg(0, Set::Sleep)),
        (Some(5), Some(0))
    );
    let e = w.level(2, Scope::Both, 385);
    assert_eq!(e, Err(Error::Invalid(Invalid::Level(385))));
    w.level(1, Scope::Active, 0).unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(0));
    assert!(
        w.b.backend.sent.last().unwrap().posted,
        "nobody waits for off"
    );
    let e = w.demand(0, Scope::Both, Demand::ON);
    assert_eq!(e, Err(Error::Unsupported(Unsupported::Demand)));
    // The multimedia rail starts at corner 56.
    let mut w = world("mmcx.lvl");
    w.level(0, Scope::Both, 16).unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(3));
    let e = w.level(4, Scope::Both, 16);
    assert_eq!(e, Err(Error::Invalid(Invalid::Client(4))));
}
#[test]
fn ldo_modes_and_order() {
    let mut w = world("L1D_E0");
    let light = Demand {
        load_ua: Some(20_000),
        ..volts(1_200_000, 1_256_000)
    };
    w.demand(0, Scope::Both, light).unwrap();
    assert_eq!(w.reg(MODE, Set::Active), Some(4));
    assert_eq!(w.reg(VOLTAGE, Set::Active), Some(1200));
    assert_eq!(w.b.backend.sent[0].commands.last().unwrap().data, 1);
    // Together they exceed 30 mA.
    w.demand(1, Scope::Both, light).unwrap();
    assert_eq!(w.reg(MODE, Set::Active), Some(5));
    assert_eq!(w.b.backend.sent[1].commands.len(), 1, "only what changed");
    w.demand(0, Scope::Both, Demand::OFF).unwrap();
    w.demand(1, Scope::Both, Demand::OFF).unwrap();
    let last = w.b.backend.sent.last().unwrap();
    assert_eq!(last.commands[0].data, 0, "off before the mode changes");
    assert_eq!(w.b.violations, [""; 0]);
}
#[test]
fn voltage_ranges() {
    let mut w = world("L6B_E0");
    w.demand(0, Scope::Both, volts(1_800_000, 3_008_000))
        .unwrap();
    w.demand(1, Scope::Both, volts(2_800_500, 3_000_000))
        .unwrap();
    assert_eq!(w.reg(VOLTAGE, Set::Active), Some(2801), "rounded up");
    for (min, max) in [
        (1_700_000, 1_750_000),
        (3_000_001, 3_000_500),
        (1_800_000, 2_000_000),
    ] {
        let e = w.demand(2, Scope::Both, volts(min, max));
        assert_eq!(e, Err(Error::Invalid(Invalid::Voltage)), "{min}");
    }
    assert_eq!(w.c.state(), State::Running);
    // Lowering normally does not wait, but this client cannot stand 2.8 V.
    w.demand(0, Scope::Both, volts(1_800_000, 1_900_000))
        .unwrap_err();
    w.demand(1, Scope::Both, Demand::OFF).unwrap();
    assert!(w.b.backend.sent.last().unwrap().posted);
    w.demand(1, Scope::Both, volts(2_800_000, 3_000_000))
        .unwrap();
    w.demand(0, Scope::Both, Demand::OFF).unwrap();
    w.demand(1, Scope::Both, volts(1_800_000, 1_900_000))
        .unwrap();
    assert!(!w.b.backend.sent.last().unwrap().posted);
    let heavy = Demand {
        load_ua: Some(u32::MAX),
        ..Demand::ON
    };
    w.demand(2, Scope::Both, heavy).unwrap();
    let e = w.demand(3, Scope::Both, heavy);
    assert_eq!(e, Err(Error::Invalid(Invalid::Load)));
}
#[test]
fn switches() {
    let mut w = world("LS1B_E0");
    w.demand(0, Scope::Both, Demand::ON).unwrap();
    assert_eq!(w.reg(ENABLE, Set::Active), Some(1));
    let e = w.demand(0, Scope::Both, volts(1, 2));
    assert_eq!(e, Err(Error::Unsupported(Unsupported::Demand)));
    assert_eq!(
        w.level(0, Scope::Both, 1),
        Err(Error::Unsupported(Unsupported::Demand))
    );
    let mut w = world("vrm.wcal");
    w.demand(0, Scope::Both, Demand::ON).unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(1));
    w.demand(0, Scope::Both, Demand::OFF).unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(0));
}
#[test]
fn optional_settings() {
    let v = Vrm {
        headroom_uv: Some(56_000),
        disabled_mode: Some(Mode::Retention),
        ..Vrm::new(900_000, 1_000_000, 950_000).modes(
            Class::Ldo7,
            Mode::Low,
            Mode::High,
            1000,
            Mode::High,
        )
    };
    let mut w = with(Rail {
        ack: true,
        ..Rail::new("L1D_E0", Kind::Vrm(v))
    });
    World::run(&w.s, w.c.start(&mut w.b, &w.s)).unwrap();
    assert_eq!(w.reg(HEADROOM, Set::Active), Some(56));
    assert_eq!(w.reg(MODE, Set::Active), Some(3));
    w.demand(0, Scope::Both, Demand::ON).unwrap();
    assert_eq!(w.reg(MODE, Set::Active), Some(7));
    w.demand(0, Scope::Both, Demand::OFF).unwrap();
    assert_eq!(w.reg(MODE, Set::Active), Some(3));
    assert!(!w.b.backend.sent.last().unwrap().posted, "always waits");
    assert_eq!(w.b.violations, [""; 0]);
}
#[test]
fn failure_and_restore() {
    let mut w = world("L1D_E0");
    let d = volts(1_200_000, 1_256_000);
    w.demand(0, Scope::Both, d).unwrap();
    // The sleep vote arrives, the active one does not.
    w.b.backend.fail = Some((w.b.backend.sent.len() + 1, HwKind::Timeout));
    assert_eq!(
        w.demand(1, Scope::Active, volts(1_250_000, 1_256_000)),
        Err(Error::Device(Fault::Rpmh(HwKind::Timeout)))
    );
    assert_eq!(w.c.state(), State::Failed);
    let e = w.demand(0, Scope::Both, d);
    assert_eq!(e, Err(Error::Invalid(Invalid::State)));
    w.restore().unwrap();
    for set in [Set::Active, Set::Sleep, Set::Wake] {
        assert_eq!(w.reg(VOLTAGE, set), Some(1200));
        assert_eq!(w.reg(ENABLE, set), Some(1));
    }
    // A failed first request falls back to the platform defaults.
    let mut w = world("cx.lvl");
    assert_eq!(w.restore(), Err(Error::Invalid(Invalid::State)));
    w.b.backend.fail = Some((0, HwKind::Timeout));
    w.level(0, Scope::Both, 64).unwrap_err();
    w.restore().unwrap();
    assert_eq!(w.reg(0, Set::Active), Some(7));
}
proptest! {
    /// Both power sets always hold the highest corner asked for in them.
    #[test]
    fn highest_corner(ops in prop::collection::vec((0u8..4, 0u8..3, 0u16..400), 1..40)) {
        let mut w = world("mxc.lvl");
        let mut want = [None::<(Scope, u16)>; N];
        for (i, scope, level) in ops {
            let scope = [Scope::Active, Scope::Sleep, Scope::Both][usize::from(scope)];
            let r = w.level(i, scope, level);
            prop_assert_eq!(r.is_ok(), level <= 384);
            if r.is_ok() {
                want[usize::from(i)] = Some((scope, level));
            }
            let top = |other| {
                let c = want.iter().flatten().filter(|c| c.0 != other).map(|c| c.1).max();
                CORNERS.iter().position(|k| *k >= c.unwrap_or(0)).unwrap() as u32
            };
            if r.is_ok() {
                let active = w.reg(0, Set::Active);
                prop_assert_eq!(active, Some(top(Scope::Sleep)));
                // Without a sleep vote the active one holds.
                prop_assert_eq!(w.reg(0, Set::Sleep).or(active), Some(top(Scope::Active)));
            }
        }
    }
    /// The regulator gives every client what it asked for.
    #[test]
    fn demands_hold(ops in prop::collection::vec((0u8..4, any::<bool>(), 1_700_000u32..3_100_000, 0u32..400_000, 0u32..30_000), 1..40)) {
        let mut w = world("L6B_E0");
        let mut want = [Demand::OFF; N];
        for (i, enabled, min, span, load) in ops {
            let d = Demand { enabled, voltage: Some((min, min + span)), load_ua: Some(load) };
            if w.demand(i, Scope::Both, d).is_ok() {
                want[usize::from(i)] = d;
            }
            prop_assert_eq!(w.c.state() != State::Failed, true);
            let Some(mv) = w.reg(VOLTAGE, Set::Active) else { continue };
            prop_assert_eq!(w.reg(ENABLE, Set::Active) == Some(1), want.iter().any(|d| d.enabled));
            for d in want {
                if let Some((lo, hi)) = d.voltage {
                    prop_assert!(lo <= mv * 1000 && mv * 1000 <= hi);
                }
            }
            let total: u32 = want.iter().filter_map(|d| d.load_ua).sum();
            if want.iter().any(|d| d.load_ua.is_some()) {
                prop_assert_eq!(w.reg(MODE, Set::Active), Some(if total >= 20_000 { 5 } else { 4 }));
            }
        }
        prop_assert_eq!(w.b.violations.len(), 0);
    }
}
