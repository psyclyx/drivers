//! Power edges with the PMUCAL domain, USB PMU gates, shared S2MPG14
//! supplies and a physical repeater target on the same test bus.
mod common;
use common::{Phy, S, world};
use eusb_repeater::{Config, Controller as Bridge, State as Mode};
use eusb_repeater_model::{ModelConfig, Repeater};
use exynos_pd::{Banks, Domain};
use exynos_pd_model::{Firmware, Injection, Model, banks};
use exynos_pmu::Gate;
use exynos_usbdrd::{
    Error, Fault, Invalid, Resource,
    hsi::{Rail, Rails, State},
};
use hw::{
    Diag, Kind, Sleep,
    time::{ms, us},
    wait::delay,
};
use i2c::Addr;
use i2c_model::SimI2c;
use regulator::{Level, Manager, shared::Port};
use s2mpg14::{
    Chip::S2mpg14 as Main,
    Controller, Mode as Enable,
    Rail::Ldo,
    supply::{Levels, Power, Switch, Voltage},
};
use s2mpg14_model::{bus, config};
use sim::{DMA_BASE, Sim, SimMmio};
use usb_pd::typec::Orientation;

const ADDRESS: Addr = Addr::new(0x25);
type Pmu<'a> = exynos_pmu::Controller<SimMmio<Model>, Firmware<'a>>;
fn pmu(s: &Sim<Model>) -> Pmu<'_> {
    exynos_pmu::Controller::new(
        s.mmio(),
        Firmware(s),
        exynos_pmu::Config {
            cpus: [0; 8],
            enables: [0; 2],
        },
    )
}
const fn exact(uv: u32) -> Voltage {
    Voltage {
        min_uv: uv,
        max_uv: uv,
        rate: Some(2_000),
    }
}
const TABLE: [[Voltage; 2]; 3] = [
    [exact(550_000), exact(600_000)],
    [exact(900_000), exact(950_000)],
    [exact(2_000_000), exact(2_100_000)],
];
struct Supplies {
    manager: [Manager<2>; 3],
    provider: [Levels<'static>; 3],
}
impl Supplies {
    fn new() -> Self {
        let rails = [Ldo(1), Ldo(2), Ldo(4)];
        Self {
            manager: core::array::from_fn(|_| Manager::new()),
            provider: core::array::from_fn(|i| {
                let sw = Switch::new(Main, rails[i], Enable::Normal).unwrap();
                Levels::new(sw, &TABLE[i]).unwrap()
            }),
        }
    }
    fn ports(&mut self) -> [Port<'_, Levels<'static>, 2>; 3] {
        let [a, b, c] = &mut self.manager;
        let [low, medium, high] = &mut self.provider;
        [
            a.port(low, 0).unwrap(),
            b.port(medium, 0).unwrap(),
            c.port(high, 0).unwrap(),
        ]
    }
    fn aux(&mut self) -> Port<'_, Levels<'static>, 2> {
        self.manager[2].port(&mut self.provider[2], 1).unwrap()
    }
}

fn edge<'a>(
    s: &'a S,
    bridge: &'a mut Bridge<'_>,
) -> impl AsyncFnMut(&mut Power<'_, SimI2c>, bool) -> eusb_repeater::Result<()> + 'a {
    async move |p: &mut Power<'_, SimI2c>, on| {
        let target = p.bus.bus.target_mut::<Repeater>(ADDRESS).unwrap();
        target.supply(s.now(), on);
        bridge.supply(p.bus, s, on, true).await
    }
}
fn use_phys(
    s: &S,
    phy: &mut Phy,
    bridge: &mut Bridge<'_>,
    b: &mut SimI2c,
    pmu: &mut Pmu<'_>,
    refuse: bool,
) {
    let mut set = async |resource, on| {
        let gate = match resource {
            Resource::Repeater => {
                if on {
                    bridge.start(b, s).await.unwrap();
                } else {
                    bridge.stop(b, s).await.unwrap();
                }
                None
            }
            Resource::Utmi => Some(Gate::Usb2),
            Resource::Pipe => Some(Gate::Usb3),
            Resource::Clocks | Resource::ClockMux => None,
        };
        if let Some(g) = gate {
            let r = if on { pmu.acquire(g) } else { pmu.release(g) };
            if r.is_err() {
                return false;
            }
            assert_eq!(pmu.enabled(g).unwrap(), on);
        }
        s.with_device(|m, _| m.resource(resource, on))
    };
    let r = s.run(phy.start(s, Orientation::Cc2, true, &mut set));
    if refuse {
        assert_eq!(
            r,
            Err(Fault::Resource {
                resource: Resource::Pipe,
                enable: true
            }
            .into())
        );
    } else {
        r.unwrap();
        s.run(phy.disable_pipe(s, &mut set)).unwrap();
        s.run(phy.enable_pipe(s, &mut set)).unwrap();
    }
    s.run(phy.stop(s, &mut set)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
}

#[test]
fn domain_and_both_isolation_gates_share_the_pmu() {
    let (s, mut phy) = world();
    let d = Sim::new(Model::default(), DMA_BASE);
    let mut p = pmu(&d);
    let id = Domain::Hsi0;
    let views = banks(&d, |u| id.uses(u));
    let map = Banks::new(&views).unwrap();
    let mut retained = vec![0; id.words()];
    let mut domain = exynos_pd::Controller::new(exynos_pd::Config::new(id), &mut retained).unwrap();
    let mut firmware = Firmware(&d);
    domain.start(&map, &p, &d).unwrap();
    assert!(!domain.powered(&p).unwrap());
    let mut b = SimI2c::new(bus(Main).with(ADDRESS, Repeater::new(ModelConfig::default())));
    let mut pmic = Controller::new(config(Main));
    s.run(pmic.start(&mut b, &s)).unwrap();
    let mut power = Power {
        pmic: &mut pmic,
        bus: &mut b,
    };
    let mut supplies = Supplies::new();
    let mut bridge = Bridge::new(Config::new(ADDRESS, &[])).unwrap();
    let mut rails = Rails::new([1, 1, 2]).unwrap();
    for refuse in [true, false] {
        s.run(rails.start(
            &mut supplies.ports(),
            &mut power,
            &s,
            &mut edge(&s, &mut bridge),
        ))
        .unwrap();
        assert_eq!(rails.state(), State::On);
        assert_eq!(bridge.state(), Mode::Powered);
        d.run(domain.set(&map, &mut p, &mut firmware, &d, true))
            .unwrap();
        for g in [Gate::Usb2, Gate::Usb3] {
            assert!(!p.enabled(g).unwrap());
        }
        if refuse {
            d.with_device(|m, _| m.inject(Injection::Pmu(Gate::Usb3.field().0.offset)));
        }
        use_phys(&s, &mut phy, &mut bridge, power.bus, &mut p, refuse);
        assert_eq!(bridge.state(), Mode::Disabled);
        assert_eq!(
            power.bus.bus.target::<Repeater>(ADDRESS).unwrap().early(),
            0
        );
        for g in [Gate::Usb2, Gate::Usb3] {
            assert!(!p.enabled(g).unwrap());
        }
        s.run(supplies.aux().level(&mut power, &s, 1)).unwrap();
        d.run(domain.set(&map, &mut p, &mut firmware, &d, false))
            .unwrap();
        assert!(!domain.powered(&p).unwrap());
        s.run(rails.stop(
            &mut supplies.ports(),
            &mut power,
            &s,
            &mut edge(&s, &mut bridge),
        ))
        .unwrap();
        assert_eq!(rails.state(), State::Off);
        assert_eq!(bridge.state(), Mode::Off);
        for (rail, mode) in [
            (Ldo(1), Enable::Off),
            (Ldo(2), Enable::Off),
            (Ldo(4), Enable::Normal),
        ] {
            assert_eq!(s.run(power.pmic.mode(power.bus, &s, rail)).unwrap(), mode);
        }
        assert_eq!(
            s.run(power.pmic.voltage(power.bus, &s, Ldo(4))).unwrap().uv,
            2_000_000
        );
        s.run(supplies.aux().level(&mut power, &s, 0)).unwrap();
        assert_eq!(
            s.run(power.pmic.mode(power.bus, &s, Ldo(4))).unwrap(),
            Enable::Off
        );
    }
}

struct Supply(Rail);
#[derive(Default)]
struct Trace {
    requests: Vec<(Rail, u16)>,
    failures: Vec<(Rail, u16)>,
    edges: Vec<bool>,
}
impl Level<Trace> for Supply {
    type Error = Kind;
    async fn level<H: Diag + Sleep + ?Sized>(
        &mut self,
        t: &mut Trace,
        h: &H,
        level: u16,
    ) -> Result<(), Kind> {
        let request = (self.0, level);
        t.requests.push(request);
        delay(h, us(10)).await;
        if t.failures.last() == Some(&request) {
            t.failures.pop().unwrap();
            return Err(Kind::Device);
        }
        Ok(())
    }
}

#[test]
fn rollback_holds_the_prefix_until_cleanup_succeeds() {
    use Rail::{High, Low, Medium};
    let (s, _) = world();
    let mut votes = Rail::ORDER.map(Supply);
    let mut trace = Trace {
        failures: vec![(Medium, 0), (High, 4)],
        ..Trace::default()
    };
    assert_eq!(Rails::new([1, 0, 3]).err(), Some(Invalid::Level.into()));
    let mut rails = Rails::new([1, 3, 4]).unwrap();
    let mut notify = async |t: &mut Trace, on| {
        t.edges.push(on);
        Ok::<_, Kind>(())
    };
    assert_eq!(
        s.run(rails.start(&mut votes, &mut trace, &s, &mut notify)),
        Err(Fault::Supply {
            rail: High,
            level: 4,
            kind: Kind::Device
        }
        .into())
    );
    assert_eq!(rails.state(), State::Failed);
    assert!(!rails.held(Low) && rails.held(Medium) && rails.held(High));
    assert_eq!(
        s.run(rails.start(&mut votes, &mut trace, &s, &mut notify)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(rails.stop(&mut votes, &mut trace, &s, &mut notify))
        .unwrap();
    assert_eq!(
        trace.requests,
        [
            (Low, 1),
            (Medium, 3),
            (High, 4),
            (Low, 0),
            (Medium, 0),
            (Medium, 0),
            (High, 0)
        ]
    );
    assert_eq!(trace.edges, []);
    assert_eq!(rails.state(), State::Off);
}

#[test]
fn every_supply_and_notification_interruption_is_recoverable() {
    for on in [true, false] {
        for step in 0..4 {
            let (s, _) = world();
            let mut rails = Rails::new([3, 1, 2]).unwrap();
            let mut votes = Rail::ORDER.map(Supply);
            let mut t = Trace::default();
            let mut notify = async |t: &mut Trace, on| {
                t.edges.push(on);
                delay(&s, us(10)).await;
                Ok::<_, Kind>(())
            };
            let limit = us(10 * step + 5);
            if on {
                assert!(
                    s.run_within(limit, rails.start(&mut votes, &mut t, &s, &mut notify))
                        .is_none()
                );
                assert_eq!(rails.state(), State::Raising);
            } else {
                s.run(rails.start(&mut votes, &mut t, &s, &mut notify))
                    .unwrap();
                assert!(
                    s.run_within(limit, rails.stop(&mut votes, &mut t, &s, &mut notify))
                        .is_none()
                );
                assert_eq!(rails.state(), State::Lowering);
            }
            s.run(rails.stop(&mut votes, &mut t, &s, &mut notify))
                .unwrap();
            for rail in Rail::ORDER {
                assert!(!rails.held(rail));
                if let Some((_, vote)) = t.requests.iter().rev().find(|(r, _)| *r == rail) {
                    assert_eq!(*vote, 0);
                }
            }
            assert_eq!(rails.state(), State::Off);
            if !t.edges.is_empty() {
                assert_eq!(t.edges.last(), Some(&false));
            }
            let sent = t.requests.len();
            s.run(rails.stop(&mut votes, &mut t, &s, &mut notify))
                .unwrap();
            assert_eq!(sent, t.requests.len());
        }
    }
}

#[test]
fn interrupted_notification_does_not_reissue_committed_regulator_changes() {
    let (s, _) = world();
    let mut rails = Rails::new([1, 2, 3]).unwrap();
    let mut t = Trace::default();
    let mut votes = Rail::ORDER.map(Supply);
    let mut notify = async |t: &mut Trace, on| {
        t.edges.push(on);
        match t.edges.len() {
            1 => Err(Kind::Timeout),
            2 => Err(Kind::Gone),
            _ => Ok(()),
        }
    };
    assert_eq!(
        s.run(rails.start(&mut votes, &mut t, &s, &mut notify)),
        Err(Fault::Notify {
            on: true,
            kind: Kind::Timeout
        }
        .into())
    );
    assert_eq!(rails.state(), State::Failed);
    assert_eq!(t.edges, [true, false]);
    assert_eq!(t.requests.len(), 6);
    s.run(rails.stop(&mut votes, &mut t, &s, &mut notify))
        .unwrap();
    assert_eq!(rails.state(), State::Off);
    assert_eq!(t.edges, [true, false, false]);
    assert_eq!(t.requests.len(), 6);
}

#[test]
fn cancellation_before_or_after_each_resource_change() {
    for nth in 0..=24 {
        let (s, mut phy) = world();
        let mut cut = sim::Interruption::new(nth);
        let mut set = async |r: Resource, on| {
            cut.around(|| {
                s.with_device(|m, _| {
                    let held = m.votes() & (1 << r as u8) != 0;
                    held == on || m.resource(r, on)
                })
            })
            .await
        };
        let r = s.run_within(ms(20), async {
            phy.start(&s, Orientation::Cc1, true, &mut set).await?;
            phy.disable_pipe(&s, &mut set).await?;
            phy.enable_pipe(&s, &mut set).await?;
            phy.stop(&s, &mut set).await
        });
        if nth == 0 {
            r.unwrap().unwrap();
        } else {
            assert!(r.is_none());
            assert_eq!(s.run(phy.stop(&s, &mut set)), Ok(()), "boundary {nth}");
        }
        assert_eq!(cut.hit(), nth != 0);
        if nth == 0 {
            assert_eq!(cut.count(), 24);
        }
        s.with_device(|m, _| {
            assert_eq!(m.votes(), 0);
            assert_eq!(m.violations(), 0);
        });
    }
}
