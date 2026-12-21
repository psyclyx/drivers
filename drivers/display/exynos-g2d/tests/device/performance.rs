//! Q-channel gate, ACPM DVFS and BTS reservations for the same frame.
use crate::common::{cfg, job, layer, open, world};
use clock::{Demand, Manager, Provider};
use exynos_bts::{
    Governor,
    vote::{Client, Fabric, Topology},
};
use exynos_cmu::{Cmu, Controller as Gate, id::GATE_G2D};
use exynos_cmu_model::{Model, ModelConfig, banks};
use exynos_g2d::{Fault, Performance, Point, Resources, State, Vote};
use gs_dvfs::{
    Controller as Domain,
    clocks::{Clocks, Output},
};
use gs_dvfs_model::{Plugin, domain};
use hw::{Diag, Kind, Sleep, Window, time::us};
use interconnect::{Path, Traffic};
use sim::{DMA_BASE, Sim, SimMmio};

const TABLE: [Point; 2] = [
    Point::from_khz(50_000, 500_000),
    Point::from_khz(100_000, 700_000),
];
#[derive(Clone, Copy, PartialEq, Eq)]
enum Id {
    Gate,
    Internal,
}

struct Bus<'p, 'd> {
    outputs: Clocks<'p, 'd, 'static>,
    manager: Manager<u8, 4>,
    plugin: Plugin,
}
struct Gates<'a>(Gate<'a, Window<SimMmio<Model>>>);
impl Provider<Bus<'_, '_>> for Gates<'_> {
    type Error = Kind;
    type Id = Id;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, '_>,
        h: &H,
        id: Id,
        vote: Demand,
    ) -> Result<(), Kind> {
        match id {
            Id::Gate => self
                .0
                .request(&mut (), h, GATE_G2D, vote)
                .await
                .map_err(|e| e.kind()),
            Id::Internal => b
                .manager
                .port(&mut b.outputs, 1)
                .request(&mut b.plugin, h, 1, vote)
                .await
                .map_err(|e| e.kind()),
        }
    }
}
struct Port(Governor<'static, u8, 1>);
impl Path<Bus<'_, '_>, Traffic> for Port {
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Bus<'_, '_>,
        h: &H,
        bw: Traffic,
    ) -> Result<(), Kind> {
        self.0
            .port(&mut b.manager.port(&mut b.outputs, 2), 0)
            .request(&mut b.plugin, h, bw)
            .await
            .map_err(|e| e.kind())
    }
}

#[test]
fn shared_clock_votes_and_directional_bts_release_after_idle() {
    let s = world();
    let cmu = Sim::new(
        Model::new(ModelConfig {
            latency: us(0),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let windows = banks(&cmu, [Cmu::Top, Cmu::G2d]);
    let mut gates = Gates(Gate::new(&windows, exynos_cmu::Config::LINUX).unwrap());
    gates.0.start(&s).unwrap();
    let mut plugin = Plugin::default();
    let mut mif = Domain::new(domain(0), false);
    let mut internal = Domain::new(domain(1), false);
    s.run(mif.start(&mut plugin, &s)).unwrap();
    s.run(internal.start(&mut plugin, &s)).unwrap();
    let mut clocks = [
        Output::new(&mut mif, 0, u32::MAX).unwrap(),
        Output::new(&mut internal, 0, u32::MAX).unwrap(),
    ];
    let mut bus = Bus {
        manager: Manager::new(),
        plugin,
        outputs: Clocks::new(&mut clocks).unwrap(),
    };
    let mut port = Port(
        Governor::new(
            Topology {
                mif: 0,
                internal: 1,
                levels: &[],
                noc: true,
            },
            [Client {
                fabric: Fabric::Nocl2aa,
                width: 16,
                realtime: false,
            }],
        )
        .unwrap(),
    );
    let mut binding = Performance {
        bus: &mut bus,
        clocks: &mut gates,
        fabric: &mut port,
        gate: Id::Gate,
        internal: Id::Internal,
        points: &TABLE,
    };
    let mut c = open::<_, 2, 1>(&s, s.mmio(), cfg(), 128).unwrap();
    s.run(c.start(&s, &mut binding)).unwrap();
    assert!(binding.clocks.0.requested(GATE_G2D));
    let layers = [layer()];
    let frame = job(1, &layers);
    let vote = s.run(c.reserve(&s, &mut binding, &[frame])).unwrap();
    assert_eq!(binding.fabric.0.bandwidth(0), Some(vote.traffic()));
    assert_eq!(
        binding.bus.manager.requested(1, 1),
        Demand::Rate(500_000_000)
    );
    assert_eq!(binding.bus.plugin.running[1], 750_000);
    let t = c.submit(&s, &frame).unwrap();
    assert!(s.run(c.wait(&s)).unwrap().contains(t));
    s.run(c.reserve(&s, &mut binding, &[])).unwrap();
    assert_eq!(binding.fabric.0.bandwidth(0), Some(Traffic::OFF));
    assert_eq!(binding.bus.manager.requested(1, 1), Demand::Off);
    assert!(binding.clocks.0.requested(GATE_G2D));
    s.run(c.stop(&s, &mut binding)).unwrap();
    assert!(!gates.0.requested(GATE_G2D));
    assert_eq!(bus.plugin.running, [500_000, 375_000]);
    gates.0.stop(&s).unwrap();
}

#[test]
fn replay_after_partial_upscale_and_interrupted_disable() {
    let s = world();
    let mut c = open::<_, 2, 1>(&s, s.mmio(), cfg(), 128).unwrap();
    let mut clocks = clock_model::Model::default();
    let mut path = interconnect_model::Directional::default();
    let mut binding = Performance {
        bus: &mut (),
        clocks: &mut clocks,
        fabric: &mut path,
        gate: 0_u8,
        internal: 1,
        points: &TABLE,
    };
    s.run(c.start(&s, &mut binding)).unwrap();
    assert_eq!(
        binding.clocks.attempts,
        [(1, Demand::Off), (0, Demand::Gate)]
    );
    binding.clocks.fail = Some((2, Kind::Device));
    let layers = [layer()];
    let frame = job(1, &layers);
    let vote = Vote::calculate(c.config(), &[frame]).unwrap();
    assert_eq!(
        s.run(c.reserve(&s, &mut binding, &[frame])),
        Err(Fault::Vote(Kind::Device).into())
    );
    assert_eq!(c.vote(), Vote::IDLE);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(binding.fabric.accepted, [Traffic::OFF, vote.traffic()]);
    s.run(c.recover(&s, &mut binding)).unwrap();
    assert_eq!(binding.fabric.accepted.last(), Some(&Traffic::OFF));
    s.run(c.run(&s, &mut binding, &frame)).unwrap();
    binding.fabric.delay = us(500);
    assert!(s.run_within(us(120), c.stop(&s, &mut binding)).is_none());
    assert_eq!(binding.clocks.attempts.last(), Some(&(0, Demand::Off)));
    assert_eq!(c.state(), State::Stopping);
    binding.fabric.delay = us(0);
    s.run(c.stop(&s, &mut binding)).unwrap();
    assert_eq!(binding.fabric.accepted.last(), Some(&Traffic::OFF));
    assert_eq!(binding.clocks.attempts.last(), Some(&(1, Demand::Off)));
    assert_eq!(c.vote(), Vote::OFF);
}

#[test]
fn missing_opp_or_duplicate_clock_rejected_before_first_change() {
    let s = world();
    let mut clocks = clock_model::Model::default();
    let mut fabric = interconnect_model::Directional::default();
    let mut binding = Performance {
        bus: &mut (),
        clocks: &mut clocks,
        fabric: &mut fabric,
        points: &TABLE,
        gate: 1_u8,
        internal: 1,
    };
    assert_eq!(s.run(binding.set(&s, Vote::IDLE)), Err(Kind::Invalid));
    binding.gate = 0;
    let mut vote = Vote {
        hz: 100_000_001,
        read: 7,
        write: 4,
        ..Vote::IDLE
    };
    assert_eq!(s.run(binding.set(&s, vote)), Err(Kind::Invalid));
    assert_eq!(binding.clocks.attempts.len(), 0);
    assert_eq!(binding.fabric.accepted.len(), 0);
    vote.hz -= 1;
    s.run(binding.set(&s, vote)).unwrap();
    assert_eq!(
        binding.fabric.accepted,
        [Traffic {
            read: 7,
            write: 4,
            peak: 6,
            rt: 0
        }]
    );
    assert_eq!(
        binding.clocks.attempts,
        [(1, Demand::Rate(700_000_000)), (0, Demand::Gate)]
    );
}
