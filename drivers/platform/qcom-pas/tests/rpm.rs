//! One remote endpoint for PIL rails and clocks. Interrupt each RPM
//! request on both sides of firmware acceptance, then shut down through
//! fresh provider ports without losing the active vote groups.
use clock::Demand;
use core::{pin::pin, task::Poll, time::Duration};
use hw::{Diag, DmaBuffer, Kind, Sleep, exec::step};
use mdt::Segment;
use qcom_pas::{
    Buffers, Config, Controller, Ports, Signals, Stop, Vote,
    power::{Clock, Group, Supply, Votes},
};
use qcom_pas_model::{Firmware, Model};
use qcom_rpm_regulator::{
    Config as Regulator, Controller as Rail, Generation, Key, Parameters, Request, Scope, Type,
};
use qcom_rpmcc::{Clock::Xo, Config as ClockPolicy, Controller as Clocks};
use rpm::{Resource, Rpm, Set, Value};
use scm::service::Pas;
use sim::{DMA_BASE, FlatRegs, Interruption, Sim};

#[derive(Default)]
struct Transport {
    fw: rpm_model::Model,
    cut: Interruption,
}
impl Rpm for Transport {
    type Error = Kind;
    async fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        set: Set,
        resource: Resource,
        values: &[rpm::Vote],
    ) -> Result<(), Kind> {
        self.cut
            .around(|| self.fw.apply(set, resource, values))
            .await
    }
}

const CX: Resource = Resource::new(*b"rwlc", 0);
const MX: Resource = Resource::new(*b"rwlm", 0);
fn rail(resource: Resource) -> Rail<2> {
    Rail::new(Regulator {
        resource,
        ty: Type::Ldo(Generation::Pmic5),
        enable_time: Duration::ZERO,
        slew_uv_per_us: 0,
    })
}
fn run(at: usize) -> usize {
    let h = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut bus = Transport::default();
    let mut clocks = Clocks::new(ClockPolicy::LINUX);
    let mut core = rail(CX);
    let mut memory = rail(MX);
    let floor = Parameters::EMPTY
        .enabled(true)
        .with(Type::Ldo(Generation::Pmic5), Key::Level, 64)
        .unwrap();
    core.stage(1, Some(Request::both(floor))).unwrap();
    h.run(core.start(&mut bus, &h)).unwrap();
    h.run(memory.start(&mut bus, &h)).unwrap();
    h.run(clocks.start(&mut bus, &h)).unwrap();
    h.run(clocks.sync(&mut bus, &h)).unwrap();

    let xo = Clock {
        id: Xo.id(),
        demand: Demand::Gate,
    };
    let proxy_clocks = [xo];
    let mut state = Votes::new([
        Group {
            supplies: &[
                Supply {
                    index: 0,
                    level: 384,
                },
                Supply {
                    index: 1,
                    level: 384,
                },
            ],
            clocks: &proxy_clocks,
        },
        Group {
            supplies: &[Supply {
                index: 0,
                level: 128,
            }],
            clocks: &[],
        },
        Group::EMPTY,
    ]);
    let fw = Firmware::new(0, true, b"load", 32);
    let image = h.alloc(4096, 4096);
    let mut scratch = [Segment::EMPTY];
    let plan = fw.plan(image.bus_addr().0, &mut scratch);
    let cfg = Config::firmware(Pas(77));
    let mut loader = Controller::new(
        Buffers {
            image,
            metadata: h.alloc(4096, 4096),
            assignment: None,
            extra: &mut [],
        },
        cfg,
    )
    .unwrap();
    let mut secure = Model::new(&h, cfg.pas, plan);
    let mut sideband = Signals::default();
    bus.cut = Interruption::new(at);
    bus.fw.sent.clear();
    let result = {
        let mut rails = [
            core.port(0, Scope::Both, false),
            memory.port(0, Scope::Both, false),
        ];
        let mut power = state.shared(&mut rails, &mut clocks, &mut bus).unwrap();
        let mut ports = Ports {
            secure: &mut secure,
            power: &mut power,
            sideband: &mut sideband,
        };
        step(pin!(async {
            loader.boot(&mut ports, &h, plan).await.unwrap();
            loader
                .shutdown(&mut ports, &h, Stop::Immediate)
                .await
                .unwrap();
        }))
    };
    let n = bus.cut.count();
    if at == 0 {
        assert_eq!(result, Poll::Ready(()));
        let resources: Vec<_> = bus.fw.sent.iter().map(|m| m.resource).collect();
        assert_eq!(&resources[..3], &[CX, MX, Xo.resource()]);
        assert_eq!(&resources[resources.len() - 3..], &[Xo.resource(), MX, CX]);
        assert_eq!(
            bus.fw.sent[0]
                .values
                .iter()
                .find(|v| v.key == Key::Level.code())
                .unwrap()
                .value,
            Value::Word(384)
        );
    } else {
        assert!(result.is_pending() && bus.cut.hit());
        assert_eq!(n, at);
        for group in [Vote::Proxy, Vote::Secure, Vote::Active] {
            assert_eq!(loader.voted(group), state.held(group));
        }
        h.run(core.restore(&mut bus, &h)).unwrap();
        h.run(memory.restore(&mut bus, &h)).unwrap();
        h.run(clocks.restore(&mut bus, &h)).unwrap();
        let mut rails = [
            core.port(0, Scope::Both, false),
            memory.port(0, Scope::Both, false),
        ];
        let mut power = state.shared(&mut rails, &mut clocks, &mut bus).unwrap();
        let mut ports = Ports {
            secure: &mut secure,
            power: &mut power,
            sideband: &mut sideband,
        };
        h.run(loader.shutdown(&mut ports, &h, Stop::Immediate))
            .unwrap();
    }
    for v in [Vote::Proxy, Vote::Secure, Vote::Active] {
        assert!(!state.held(v) && !loader.voted(v));
    }
    assert!(loader.into_buffers().is_ok());
    assert_eq!(
        bus.fw.get(Set::Active, CX, Key::Level.code()),
        Some(Value::Word(64))
    );
    assert_eq!(bus.fw.get(Set::Active, MX, Key::Level.code()), None);
    assert_eq!(bus.fw.get(Set::Active, MX, Key::Enable.code()), None);
    assert_eq!(clocks.requested(Xo.id()).unwrap(), Demand::Off);
    assert_eq!(
        bus.fw.get(Set::Sleep, Xo.resource(), Xo.key()),
        Some(Value::Word(0))
    );
    n
}

#[test]
fn proxy_levels_and_clock_over_one_transport() {
    let n = run(0);
    println!("{n} RPM boundaries");
    assert!(n >= 12);
    for at in 1..=n {
        run(at);
    }
}
