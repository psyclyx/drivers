//! Publish synthetic camera workloads through GCC and RPM NoC paths.
//! Provider IDs belong to the selected controller IP revision.
use clock::Demand;
use hw::{Kind, Window};
use interconnect::Bandwidth as Bw;
use qcom_cc::{
    Block, Config as CcConfig, Controller as Clocks, Edit, Inputs,
    gcc::{
        GCC_CAMERA_AHB_CLK as BUS, GCC_CAMSS_AXI_CLK as CAM, GCC_CAMSS_NRT_AXI_CLK as NRT,
        GCC_CAMSS_RT_AXI_CLK as RT, GCC_CAMSS_TOP_AHB_CLK as TOP,
    },
};
use qcom_cc_model::{Model as Gcc, Stall, Supplies};
use qcom_cpas::{
    Bandwidth, Clock, Config, Controller, Error, Fault, Merge, Node, Path, Policy,
    publish::{Allocation, Bindings, Level, Manager, Ports, Route, Step},
};
use qcom_cpas_model::{CpasModel, Fault as Injection, ModelConfig, TOP_BASE};
use qcom_icc::{
    Binding, Config as Profile, Controller as Fabric, Path as Link,
    holi::{MASTER_AMPSS_M0, MASTER_CAMNOC_HF, MASTER_CAMNOC_SF, SLAVE_CAMERA_CFG, SLAVE_EBI},
};
use qcom_icc_model::{Clocks as FabricClocks, Model as NoC, Service};
use sim::{DMA_BASE, Sim};

const TREE: [Node; 4] = [
    Node::Leaf {
        client: 0,
        parent: 2,
        factor: 1,
    },
    Node::Leaf {
        client: 1,
        parent: 3,
        factor: 1,
    },
    Node::Port {
        merge: Merge::Sum,
        factor: 0,
        peak: true,
    },
    Node::Port {
        merge: Merge::Sum,
        factor: 0,
        peak: false,
    },
];
const LEVELS: &[Level] = &[
    Level {
        id: 1,
        ahb_hz: 40_000_000,
        bandwidth: Bw::kbps(0, 45_000),
    },
    Level {
        id: 2,
        ahb_hz: 80_000_000,
        bandwidth: Bw::kbps(0, 100_000),
    },
];
fn path(node: u8, camera: u64, average: u64, peak: u64) -> Path {
    Path {
        node,
        rate: Bandwidth {
            camera,
            average,
            peak,
        },
    }
}

#[test]
fn camera_rate_and_memory_routes_survive_lost_provider_acknowledgements() {
    let s = Sim::new(CpasModel::new(ModelConfig::default()), DMA_BASE);
    let mut cpas = Controller::new(
        Window::new(s.mmio(), TOP_BASE),
        s.mmio(),
        Config {
            verify_active: true,
            ..Config::default()
        },
    )
    .unwrap();
    let gcc = Sim::new(Gcc::new(Block::Gcc), DMA_BASE);
    let mut clock = Clocks::new(gcc.mmio(), CcConfig::new(Block::Gcc, Inputs::default()));
    let mut rails = Supplies::default();
    s.run(clock.start(&mut rails, &s)).unwrap();
    let memory = Sim::new(NoC::default(), DMA_BASE);
    let system = Sim::new(NoC::default(), DMA_BASE);
    let mut fabric = Fabric::<_, _, 3>::new(memory.mmio(), system.mmio(), Profile::HOLI).unwrap();
    let mut rpm = Service::default();
    let mut clocks = FabricClocks::default();
    s.run(fabric.start(&mut rpm, &mut clocks, &s)).unwrap();
    let links = [
        Binding {
            client: 0,
            path: Link::new(MASTER_AMPSS_M0, SLAVE_CAMERA_CFG).unwrap(),
            active_only: true,
        },
        Binding {
            client: 1,
            path: Link::new(MASTER_CAMNOC_HF, SLAVE_EBI).unwrap(),
            active_only: false,
        },
        Binding {
            client: 2,
            path: Link::new(MASTER_CAMNOC_SF, SLAVE_EBI).unwrap(),
            active_only: false,
        },
    ];
    let mut owner = Manager::new(
        TREE,
        Policy {
            clock: Some(Clock {
                width: 16,
                margin: 10,
                minimum: 19_200_000 * 16,
            }),
            ..Policy::LINUX
        },
        Bindings {
            ahb: TOP,
            camera: Some(CAM),
            levels: LEVELS,
            routes: [Route::Ahb, Route::Memory(2), Route::Memory(3)],
        },
    )
    .unwrap();
    let gates = |demand| [BUS, NRT, RT].map(|id| Edit { id, demand });
    s.run(clock.apply(&mut rails, &s, &gates(Demand::Gate)))
        .unwrap();
    s.run(clock.sync(&mut rails, &s)).unwrap();
    s.run(fabric.sync(&mut rpm, &mut clocks, &s)).unwrap();
    {
        let mut slots = fabric.ports(&mut clocks, links).unwrap();
        let mut p = Ports {
            clocks: &mut clock,
            power: &mut rails,
            fabric: &mut slots,
            bus: &mut rpm,
        };
        owner
            .prepare(
                0,
                Some(1),
                &[path(0, 1_250_000_000, 80_000_000, 450_000_000)],
            )
            .unwrap();
        s.run(owner.publish(&s, &mut p)).unwrap();
        assert_eq!(p.clocks.rate(TOP), Ok(40_000_000));
        assert_eq!(p.clocks.rate(CAM), Ok(150_000_000));
        s.run(cpas.start(&s)).unwrap();
        let before = *owner.current();
        owner
            .prepare(
                1,
                Some(2),
                &[path(1, 3_000_000_000, 240_000_000, 720_000_000)],
            )
            .unwrap();
        let next = *owner.pending().unwrap().0;
        assert_eq!(next.camera_hz, 206_250_000);
        assert_eq!(
            next.paths,
            [
                LEVELS[1].bandwidth,
                Bw::kbps(80_000, 450_000),
                Bw::kbps(240_000, 0)
            ]
        );
        p.bus.backend.fail = Some((p.bus.backend.sent.len() + 1, Kind::Gone));
        assert_eq!(s.run(owner.publish(&s, &mut p)), Err(Error::Gone));
        assert_eq!(owner.pending(), Some((&next, Step::Reserve)));
        assert_eq!(p.fabric.pending(), Some(&next.paths));
        assert_eq!(*owner.current(), before);
        assert_eq!(p.clocks.rate(CAM), Ok(150_000_000));
        s.run(p.fabric.restore(p.bus, &s)).unwrap();
        gcc.with_device(|g, _| g.stall = Some(Stall::Update));
        assert!(matches!(
            s.run(owner.publish(&s, &mut p)),
            Err(Error::Device(Fault::Clock(_)))
        ));
        assert_eq!(owner.pending(), Some((&next, Step::Raise)));
        assert_eq!(*owner.current(), before);
        gcc.with_device(|g, _| g.stall = None);
        s.run(p.clocks.restore(p.power, &s)).unwrap();
        s.run(owner.publish(&s, &mut p)).unwrap();
        assert_eq!(p.clocks.rate(TOP), Ok(80_000_000));
        assert_eq!(p.clocks.rate(CAM), Ok(240_000_000));
        assert_eq!(
            p.fabric.committed().map(|r| r.unwrap().bandwidth),
            next.paths
        );
        owner.prepare(1, None, &[]).unwrap();
        s.run(owner.publish(&s, &mut p)).unwrap();
        assert_eq!(*owner.current(), before);

        s.with_device(|m, _| m.inject(Injection::Deny));
        assert_eq!(s.run(cpas.stop(&s)), Err(Fault::Denied.into()));
        assert_eq!(p.clocks.enabled(CAM), Ok(true));
        assert_eq!(
            p.fabric.committed().map(|r| r.unwrap().bandwidth),
            before.paths
        );
        s.with_device(|m, _| m.inject(Injection::Recover));
        s.run(cpas.stop(&s)).unwrap();
        owner.prepare(0, None, &[]).unwrap();
        s.run(owner.publish(&s, &mut p)).unwrap();
        assert_eq!(owner.current(), &Allocation::OFF);
    }
    assert_eq!(fabric.clients(), &[None; 3]);
    s.run(clock.apply(&mut rails, &s, &gates(Demand::Off)))
        .unwrap();
    assert_eq!(clock.enabled(CAM), Ok(false));
    assert_eq!(clock.enabled(TOP), Ok(false));
    s.run(clock.stop(&mut rails, &s)).unwrap();
    s.run(fabric.stop(&mut rpm, &mut clocks, &s)).unwrap();
}
