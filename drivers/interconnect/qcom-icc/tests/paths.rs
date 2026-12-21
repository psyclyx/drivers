//! Routing, hardware policy and vote lifetimes.
use hw::testing::ZeroMmio;
use proptest::prelude::*;
use qcom_icc::{
    Bandwidth, Binding, Config, Controller, Edit, Error, Fabric, Id, Invalid, Path, Plan, Request,
    State,
    holi::{
        MASTER_MDP_PORT0, MASTER_QUP_1, MASTER_SDCC_2, MASTER_UFS_MEM, NODES, RESOURCES, SLAVE_EBI,
    },
    vote::{BW, KEEPALIVE, MAX_HZ},
};
use qcom_icc_model::{Clocks, Model, RESET, Service};
use rpm::{
    Resource,
    Set::{Active, Sleep},
    Value,
};
use sim::{DMA_BASE, Sim};
fn request(start: Id, avg: u32, peak: u32, active_only: bool) -> Request {
    Request {
        path: Path::new(start, SLAVE_EBI).unwrap(),
        bandwidth: Bandwidth::kbps(avg, peak),
        active_only,
    }
}
#[test]
fn topology() {
    let mut pairs = 0;
    let mut length = 0;
    for (i, n) in NODES.iter().enumerate() {
        assert_eq!(Id::from_binding(n.id.binding()), Ok(n.id));
        assert_eq!(n.id.node(), &NODES[i]);
        assert_ne!(n.width, 0);
        assert_ne!(n.channels, 0);
        for endpoint in &NODES {
            if let Ok(path) = Path::new(n.id, endpoint.id) {
                pairs += 1;
                let nodes = path.nodes();
                length = length.max(nodes.len());
                assert_eq!(nodes.first(), Some(&n.id));
                assert_eq!(nodes.last(), Some(&endpoint.id));
                for edge in nodes.windows(2) {
                    assert!(edge[0].node().links.contains(&edge[1]));
                }
            }
        }
    }
    assert_eq!((pairs, length), (1505, 8));
    assert_eq!(RESOURCES.len(), 19);
    for resource in RESOURCES {
        assert_eq!(
            NODES
                .iter()
                .filter(|n| n.resource() == Some(resource))
                .count(),
            1
        );
    }
    assert_eq!(
        MASTER_QUP_1.node().resource(),
        Some(Resource::new(*b"bmas", 41))
    );
    assert_eq!(
        SLAVE_EBI.node().resource(),
        Some(Resource::new(*b"bslv", 0))
    );
    assert_eq!(
        Id::from_binding(511),
        Err(Error::Invalid(Invalid::Binding(511)))
    );
    assert!(Id::from_binding(577).is_err());
    assert!(Path::new(SLAVE_EBI, MASTER_UFS_MEM).is_err());
}
#[test]
fn bridges() {
    for (start, expected) in [
        (MASTER_MDP_PORT0, &[14, 570, 34, 574, 37, 560, 1, 512][..]),
        (MASTER_UFS_MEM, &[27, 567, 19, 564, 3, 512][..]),
    ] {
        let route = Path::new(start, SLAVE_EBI).unwrap();
        assert!(
            route
                .nodes()
                .iter()
                .map(|id| id.binding())
                .eq(expected.iter().copied())
        );
    }
}
#[test]
fn shared_memory() {
    let reads = Some(request(MASTER_UFS_MEM, 800_000, 0, false));
    let scanout = Some(request(MASTER_MDP_PORT0, 400_000, 480_000, true));
    let mut cfg = Config::HOLI;
    cfg.policy(Fabric::Bimc).util_percent = 125;
    let plan = Plan::calculate(&cfg, &[reads, scanout], &[], false).unwrap();
    assert_eq!(plan.bandwidth(SLAVE_EBI, Active), Some(1_200_000_000));
    assert_eq!(plan.bandwidth(SLAVE_EBI, Sleep), Some(800_000_000));
    assert_eq!(plan.rate(Fabric::Bimc, Active), 187_500_000);
    assert_eq!(plan.rate(Fabric::Bimc, Sleep), 125_000_000);
    assert_eq!(plan.rate(Fabric::System, Active), 100_000_000);
    assert_eq!(plan.rate(Fabric::Realtime, Active), 15_000_000);
    assert_eq!(plan.rate(Fabric::Realtime, Sleep), 0);
}
#[test]
fn fractional_minimum_reaches_rpmcc() {
    use qcom_rpmcc::Clock;
    let mut cfg = Config::HOLI;
    cfg.policy(Fabric::Realtime).util_percent = 142;
    let req = request(MASTER_MDP_PORT0, 631, 0, true);
    let p = Plan::calculate(&cfg, &[Some(req)], &[], false).unwrap();
    // 631,000 bytes/s at 142 percent on a 32-byte port requires
    // 28,000.625 Hz. Truncating here would leave a 28 kHz vote.
    let rate = p.rate(Fabric::Realtime, Active);
    assert_eq!(rate, 28_001);
    assert_eq!(p.rate(Fabric::Realtime, Sleep), 0);
    let votes = Clock::Mmrt
        .votes(clock::Demand::Off, clock::Demand::Rate(u64::from(rate)))
        .unwrap();
    assert_eq!(votes.active, 29);
    assert_eq!(votes.sleep, 0);
}
#[test]
fn wide_and_overflow() {
    let mut r = request(MASTER_SDCC_2, 100, 0, false);
    r.bandwidth.average = u64::MAX;
    let cfg = Config::HOLI;
    let plan = Plan::calculate(&cfg, &[Some(r)], &[], false).unwrap();
    assert_eq!(plan.rate(Fabric::Bimc, Sleep), MAX_HZ);
    assert_eq!(plan.bandwidth(SLAVE_EBI, Active), Some(u64::MAX));
    assert_eq!(
        Plan::calculate(&cfg, &[Some(r); 2], &[], false),
        Err(Error::Invalid(Invalid::Overflow))
    );
    let edit = Edit {
        client: 0,
        request: Some(r),
    };
    assert_eq!(
        Plan::calculate(&cfg, &[None], &[edit; 2], false),
        Err(Error::Invalid(Invalid::Client))
    );
    let mut cfg = cfg;
    cfg.policy(Fabric::Bimc).bus = 12;
    assert_eq!(cfg.validate(), Err(Error::Invalid(Invalid::Policy)));
}
fn sim() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
#[test]
fn qos_and_keepalive() {
    let (s, t) = (sim(), sim());
    let mut cfg = Config::HOLI;
    cfg.policy(Fabric::Bimc).keepalive = true;
    let mut icc = Controller::<_, _, 1>::new(s.mmio(), t.mmio(), cfg).unwrap();
    let mut clocks = Clocks::default();
    let mut fw = Service::default();
    s.run(icc.start(&mut fw, &mut clocks, &s)).unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.touched(), 23);
        assert_eq!(d.get(0x8300), RESET | 1);
        assert_eq!(d.get(0x1_0300), RESET & !1);
        assert_eq!(d.get(0x1_834c), (RESET & !0x707) | 0x606);
        assert_eq!(d.get(0x8340), RESET & !0x707);
    });
    t.with_device(|d, _| {
        assert_eq!(d.touched(), 17);
        assert_eq!(d.get(0x1_a008), (RESET & !0x78) | 8);
        assert_eq!(d.get(0x2_e008), (RESET & !0x78) | 0x20);
    });
    assert_eq!(icc.sent().rate(Fabric::Bimc, Active), MAX_HZ);
    s.run(icc.sync(&mut fw, &mut clocks, &s)).unwrap();
    assert_eq!(icc.sent().rate(Fabric::Bimc, Active), KEEPALIVE);
    s.run(icc.stop(&mut fw, &mut clocks, &s)).unwrap();
    assert_eq!(icc.sent(), &Plan::OFF);
}
#[test]
fn unlatched_qos_blocks_handoff() {
    use qcom_icc::regs::{BIMC_STRIDE, M_BKE_HEALTH_3, QNOC_STRIDE, QOSGEN_MAINCTL_LO};
    use qcom_icc_model::Fault;
    let (s, t) = (sim(), sim());
    let mut icc = Controller::<_, _, 1>::new(s.mmio(), t.mmio(), Config::HOLI).unwrap();
    let mut cc = Clocks::default();
    let mut fw = Service::default();
    let health = M_BKE_HEALTH_3.at(6, BIMC_STRIDE).offset;
    s.with_device(|d, _| d.inject(Some(Fault::Unlatched(health))));
    let bad = |offset| Err(Error::Device(qcom_icc::Fault::Readback(offset)));
    assert_eq!(s.run(icc.start(&mut fw, &mut cc, &s)), bad(health));
    assert_eq!(icc.state(), State::Failed);
    assert_eq!(t.with_device(|d, _| d.touched()), 0);
    assert_eq!(icc.sent().rate(Fabric::Bimc, Active), KEEPALIVE);
    s.with_device(|d, _| d.inject(None));
    // The last system port is just as important as the first.
    let sys = QOSGEN_MAINCTL_LO.at(34, QNOC_STRIDE).offset;
    t.with_device(|d, _| d.inject(Some(Fault::Unlatched(sys))));
    assert_eq!(s.run(icc.restore(&mut fw, &mut cc, &s)), bad(sys));
    assert_eq!(icc.state(), State::Failed);
    assert_eq!(icc.sent().rate(Fabric::System, Active), KEEPALIVE);
    t.with_device(|d, _| d.inject(None));
    s.run(icc.restore(&mut fw, &mut cc, &s)).unwrap();
    assert_eq!(s.with_device(|d, _| d.get(health) & 0x707), 0x606);
    assert_eq!(t.with_device(|d, _| d.get(sys) & 0x78), 0x40);
    s.run(icc.stop(&mut fw, &mut cc, &s)).unwrap();
}
#[test]
fn interrupted_qos() {
    use qcom_icc_model::{Fault, ModelConfig};
    let cfg = ModelConfig { reset: 0x1234_fedc };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let t = sim();
    let mut icc = Controller::<_, _, 1>::new(s.mmio(), t.mmio(), Config::HOLI).unwrap();
    let mut clocks = Clocks::default();
    let mut fw = Service::default();
    let health = qcom_icc::regs::M_BKE_HEALTH_3
        .at(6, qcom_icc::regs::BIMC_STRIDE)
        .offset;
    s.with_device(|d, _| {
        assert_eq!(d.config(), cfg);
        d.inject(Some(Fault::Isolate(health)));
    });
    assert_eq!(s.run(icc.start(&mut fw, &mut clocks, &s)), Err(Error::Gone));
    assert_eq!(icc.state(), State::Failed);
    s.with_device(|d, _| {
        assert_eq!(d.get(health), cfg.reset);
        d.inject(None);
    });
    assert_eq!(t.with_device(|d, _| d.touched()), 0);
    s.run(icc.restore(&mut fw, &mut clocks, &s)).unwrap();
    assert_eq!(
        s.with_device(|d, _| d.get(health)),
        (cfg.reset & !0x707) | 0x606
    );
    assert_eq!(t.with_device(|d, _| d.touched()), 17);
    s.run(icc.stop(&mut fw, &mut clocks, &s)).unwrap();
}
#[test]
fn partial_update() {
    let s = sim();
    let system = sim();
    let mut icc = Controller::<_, _, 2>::new(s.mmio(), system.mmio(), Config::HOLI).unwrap();
    let mut clocks = Clocks::default();
    let mut fw = Service::default();
    s.run(icc.start(&mut fw, &mut clocks, &s)).unwrap();
    let next = Some(request(MASTER_UFS_MEM, 500_000, 900_000, false));
    fw.backend.fail = Some((3, hw::Kind::Gone));
    assert_eq!(
        s.run(icc.set(&mut fw, &mut clocks, &s, 0, next)),
        Err(Error::Gone)
    );
    assert_eq!(icc.state(), State::Failed);
    assert_eq!(icc.clients()[0], None);
    assert_ne!(icc.sent().rate(Fabric::System, Active), 0);
    s.run(icc.restore(&mut fw, &mut clocks, &s)).unwrap();
    assert_eq!(icc.sent(), &Plan::OFF);
    for r in RESOURCES {
        assert_eq!(fw.backend.get(Active, r, BW), Some(Value::Wide(0)));
    }
    let previous = fw.backend.sent.len();
    clocks.fail = Some((clocks.attempts.len(), hw::Kind::Device));
    assert!(s.run(icc.set(&mut fw, &mut clocks, &s, 0, next)).is_err());
    assert_eq!(fw.backend.sent.len(), previous);
    s.run(icc.restore(&mut fw, &mut clocks, &s)).unwrap();
    s.run(icc.set(&mut fw, &mut clocks, &s, 0, next)).unwrap();
    let n = fw.backend.sent.len();
    s.run(icc.set(&mut fw, &mut clocks, &s, 0, next)).unwrap();
    assert_eq!(fw.backend.sent.len(), n);
    clocks.fail = Some((clocks.attempts.len(), hw::Kind::Device));
    assert!(s.run(icc.set(&mut fw, &mut clocks, &s, 0, None)).is_err());
    assert_eq!(
        fw.backend.get(Active, Resource::new(*b"bslv", 0), BW),
        Some(Value::Wide(0))
    );
    assert_eq!(icc.clients()[0], next);
    s.run(icc.restore(&mut fw, &mut clocks, &s)).unwrap();
    assert_eq!(icc.sent().bandwidth(SLAVE_EBI, Active), Some(500_000_000));
}
#[test]
fn shared_rpm() {
    use qcom_rpmcc::{Clock, Config as Rates, Controller as Rpmcc};
    let s = sim();
    let system = sim();
    let mut icc = Controller::<_, _, 2>::new(s.mmio(), system.mmio(), Config::HOLI).unwrap();
    let mut clocks = Rpmcc::new(Rates::LINUX);
    let mut fw = rpm_model::Model::default();
    s.run(clocks.start(&mut fw, &s)).unwrap();
    s.run(icc.start(&mut fw, &mut clocks, &s)).unwrap();
    let paths = [
        Edit {
            client: 0,
            request: Some(request(MASTER_UFS_MEM, 800_000, 0, false)),
        },
        Edit {
            client: 1,
            request: Some(request(MASTER_MDP_PORT0, 400_000, 900_000, true)),
        },
    ];
    s.run(icc.apply(&mut fw, &mut clocks, &s, &paths)).unwrap();
    s.run(icc.sync(&mut fw, &mut clocks, &s)).unwrap();
    s.run(clocks.sync(&mut fw, &s)).unwrap();
    assert_eq!(clocks.votes(Clock::Bimc).active, 225_000);
    assert_eq!(clocks.votes(Clock::Bimc).sleep, 100_000);
    assert_eq!(clocks.votes(Clock::Mmrt).active, 28125);
    assert_eq!(clocks.votes(Clock::Mmrt).sleep, 0);
    assert_eq!(
        fw.get(Active, Resource::new(*b"bslv", 0), BW),
        Some(Value::Wide(1_200_000_000))
    );
    s.run(icc.stop(&mut fw, &mut clocks, &s)).unwrap();
    assert_eq!(clocks.votes(Clock::Bimc).active, 0);
    s.run(clocks.stop(&mut fw, &s)).unwrap();
}
fn bindings() -> [Binding; 2] {
    use qcom_icc::holi::{MASTER_AMPSS_M0, SLAVE_UFS_MEM_CFG};
    [
        Binding {
            client: 1,
            path: Path::new(MASTER_UFS_MEM, SLAVE_EBI).unwrap(),
            active_only: false,
        },
        Binding {
            client: 0,
            path: Path::new(MASTER_AMPSS_M0, SLAVE_UFS_MEM_CFG).unwrap(),
            active_only: true,
        },
    ]
}

#[test]
fn ports() {
    use hw::time::ms;
    use interconnect::Path as _;
    let s = sim();
    let system = sim();
    let mut c = Controller::<_, _, 2>::new(s.mmio(), system.mmio(), Config::HOLI).unwrap();
    let mut cc = Clocks::default();
    let mut fw = Service::default();
    assert!(matches!(
        c.ports(&mut cc, []),
        Err(Error::Invalid(Invalid::Client))
    ));
    let off = [Bandwidth::ZERO; 2];
    let on = [
        Bandwidth::kbps(40_000, 800_000),
        Bandwidth::kbps(20_000, 60_000),
    ];
    let invalid = Err(Error::Invalid(Invalid::State));
    assert_eq!(
        s.run(
            c.ports(&mut cc, bindings())
                .unwrap()
                .request(&mut fw, &s, on)
        ),
        invalid
    );
    s.run(c.start(&mut fw, &mut cc, &s)).unwrap();
    s.run(c.sync(&mut fw, &mut cc, &s)).unwrap();
    // Two valid slots whose aggregate cannot fit must not become pending.
    {
        let mut duplicate = bindings();
        duplicate[1].path = duplicate[0].path;
        let mut pair = c.ports(&mut cc, duplicate).unwrap();
        let wide = Bandwidth {
            average: u64::MAX,
            peak: 0,
        };
        assert_eq!(
            s.run(pair.request(&mut fw, &s, [wide; 2])),
            Err(Error::Invalid(Invalid::Overflow))
        );
        assert_eq!(pair.pending(), None);
        assert_eq!(pair.committed(), [None; 2]);
    }
    let mut pair = c.ports(&mut cc, bindings()).unwrap();
    assert_eq!(s.run(pair.retry(&mut fw, &s)), invalid);
    fw.backend.fail = Some((fw.backend.sent.len() + 1, hw::Kind::Gone));
    assert_eq!(s.run(pair.request(&mut fw, &s, on)), Err(Error::Gone));
    assert_eq!(pair.pending(), Some(&on));
    assert_eq!(pair.committed(), [None; 2]);
    assert_eq!(s.run(pair.request(&mut fw, &s, off)), invalid);
    // A failed replay retains the original vector.
    fw.backend.fail = Some((fw.backend.sent.len(), hw::Kind::Gone));
    assert_eq!(s.run(pair.retry(&mut fw, &s)), Err(Error::Gone));
    assert_eq!(pair.pending(), Some(&on));
    s.run(pair.retry(&mut fw, &s)).unwrap();
    let saved = pair.committed();
    assert_eq!(saved.map(|entry| entry.unwrap().bandwidth), on);
    assert_eq!(saved.map(|entry| entry.unwrap().active_only), [false, true]);
    assert_eq!(pair.pending(), None);
    pair.clocks().delay = ms(5);
    assert!(
        s.run_within(ms(1), pair.request(&mut fw, &s, off))
            .is_none()
    );
    assert_eq!(pair.pending(), Some(&off));
    assert_eq!(pair.committed(), saved);
    assert!(s.run_within(ms(1), pair.restore(&mut fw, &s)).is_none());
    assert_eq!(pair.pending(), Some(&off));
    pair.clocks().delay = ms(0);
    s.run(pair.restore(&mut fw, &s)).unwrap();
    assert_eq!(pair.pending(), None);
    assert_eq!(pair.committed(), saved);
    s.run(pair.request(&mut fw, &s, [on[0], off[1]])).unwrap();
    assert_eq!(pair.committed(), [saved[0], None]);
    assert_eq!(c.clients(), &[None, saved[0]]);
    s.run(c.stop(&mut fw, &mut cc, &s)).unwrap();
}

#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut fw = Service::default();
    let mut clocks = Clocks::default();
    let mut icc = Controller::<_, _, 4>::new(ZeroMmio, ZeroMmio, Config::HOLI).unwrap();
    {
        use interconnect::Path as _;
        let path = Path::new(MASTER_UFS_MEM, SLAVE_EBI).unwrap();
        let mut port = icc.port(&mut clocks, 0, path, true).unwrap();
        let f = port.request(&mut fw, &h, Bandwidth::ZERO);
        hw::testing::assert_send(&f);
        println!("port {}", size_of_val(&f));
    }
    {
        use interconnect::Path as _;
        let mut ports = icc.ports(&mut clocks, bindings()).unwrap();
        {
            let f = ports.request(&mut fw, &h, [Bandwidth::ZERO; 2]);
            hw::testing::assert_send(&f);
            println!("ports {}", size_of_val(&f));
        }
        {
            let f = ports.retry(&mut fw, &h);
            hw::testing::assert_send(&f);
            println!("retry {}", size_of_val(&f));
        }
        {
            let f = ports.restore(&mut fw, &h);
            hw::testing::assert_send(&f);
            println!("recover {}", size_of_val(&f));
        }
    }
    {
        let f = icc.start(&mut fw, &mut clocks, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = icc.apply(&mut fw, &mut clocks, &h, &[]);
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = icc.sync(&mut fw, &mut clocks, &h);
        hw::testing::assert_send(&f);
        println!("sync {}", size_of_val(&f));
    }
    {
        let f = icc.restore(&mut fw, &mut clocks, &h);
        hw::testing::assert_send(&f);
        println!("restore {}", size_of_val(&f));
    }
    {
        let f = icc.stop(&mut fw, &mut clocks, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn ports_check_indices(keys in proptest::array::uniform3(0usize..8)) {
        let mut c = Controller::<_, _, 4>::new(ZeroMmio, ZeroMmio, Config::HOLI).unwrap();
        let mut cc = Clocks::default();
        let routes = keys.map(|client| Binding { client, ..bindings()[0] });
        let [a, b, d] = keys;
        let expected = keys.iter().all(|k| *k < 4) && a != b && a != d && b != d;
        prop_assert_eq!(c.ports(&mut cc, routes).is_ok(), expected);
    }

    #[test]
    fn minimum_clock(
        index in 0..NODES.len(),
        utilization in 1u16..=u16::MAX,
        average in prop_oneof![0u64..=u64::from(u32::MAX), any::<u64>()],
        peak in prop_oneof![0u64..=u64::from(u32::MAX), any::<u64>()],
    ) {
        let n = &NODES[index];
        let mut cfg = Config::HOLI;
        cfg.policy(n.fabric).util_percent = utilization;
        let req = Request {
            path: Path::new(n.id, n.id).unwrap(),
            bandwidth: Bandwidth { average, peak },
            active_only: false,
        };
        let p = Plan::calculate(&cfg, &[Some(req)], &[], false).unwrap();
        let rate = p.rate(n.fabric, Active);
        let meets = |hz: u32| {
            let bytes = u128::from(hz) * u128::from(n.width);
            bytes >= u128::from(peak)
                && bytes * 100 * u128::from(n.channels)
                    >= u128::from(average) * u128::from(utilization)
        };
        prop_assert!(rate == MAX_HZ || meets(rate));
        prop_assert!(rate == 0 || !meets(rate - 1));
        prop_assert_eq!(p.rate(n.fabric, Sleep), rate);
    }

    #[test]
    fn aggregate(avg in 0u32..u32::MAX, peak in 0u32..u32::MAX, active_only in any::<bool>()) {
        let r = request(MASTER_MDP_PORT0, avg, peak, active_only);
        let p = Plan::calculate(&Config::HOLI, &[Some(r)], &[], false).unwrap();
        let hz = (u64::from(avg) * 500).max(u64::from(peak) * 1000)
            .div_ceil(4).min(u64::from(MAX_HZ)) as u32;
        prop_assert_eq!(p.rate(Fabric::Bimc, Active), hz);
        prop_assert_eq!(p.rate(Fabric::Bimc, Sleep), if active_only { 0 } else { hz });
    }
}

#[test]
fn bound() {
    use interconnect::{OperatingPoints, Path as _, Vote};
    use qcom_icc::holi::MASTER_AMPSS_M0;
    let s = sim();
    let mut fw = Service::default();
    let mut cc = Clocks::default();
    let system = sim();
    let mut c = Controller::<_, _, 2>::new(s.mmio(), system.mmio(), Config::HOLI).unwrap();
    let path = Path::new(MASTER_AMPSS_M0, SLAVE_EBI).unwrap();
    assert!(matches!(
        c.port(&mut cc, 2, path, true),
        Err(Error::Invalid(Invalid::Client))
    ));
    let vote = Vote {
        average: 10,
        peak: 501,
    }
    .bandwidth(OperatingPoints::new(&[100, 500, 1000]).unwrap());
    s.run_within(hw::time::ms(20), async {
        c.start(&mut fw, &mut cc, &s).await.unwrap();
        c.sync(&mut fw, &mut cc, &s).await.unwrap();
        let mut client = c.port(&mut cc, 1, path, true).unwrap();
        client.request(&mut fw, &s, vote).await.unwrap();
        assert_eq!(c.clients()[1].unwrap().bandwidth, vote);
        assert_eq!(c.sent().bandwidth(SLAVE_EBI, Active), Some(10_485_000));
        assert_eq!(c.sent().bandwidth(SLAVE_EBI, Sleep), Some(0));
        c.port(&mut cc, 1, path, true)
            .unwrap()
            .request(&mut fw, &s, Bandwidth::ZERO)
            .await
            .unwrap();
        assert_eq!(c.clients()[1], None);
        assert_eq!(c.sent().bandwidth(SLAVE_EBI, Active), Some(0));
        c.stop(&mut fw, &mut cc, &s).await.unwrap();
    })
    .unwrap();
}
