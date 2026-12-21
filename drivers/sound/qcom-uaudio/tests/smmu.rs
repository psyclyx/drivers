//! QMI lease publication through an attached SMMU-v2 context.
use hw::{
    BusAddr, DmaBuffer, Kind, Mmio,
    time::{ms, us},
};
use iommu::Access;
use probe::{Faulty, Removal, audit};
use qcom_uaudio::{Bus, Controller, Outcome, Request, Slot, State, Token, wire};
use qcom_uaudio_model::{CONFIG, Host, Model as Socket, ModelConfig, PLAY, extent};
use sim::Sim;
use smmu_v2::{Config, Controller as Smmu, Domain, Policy, Query, Resume, Stream, regs::GR0};
use smmu_v2_model::{BYTES, FIRST, Injection, Model};

const SID: u16 = FIRST + 7;
const REQUEST: Request = Request {
    token: Token {
        card: 0,
        ..PLAY.token
    },
    ..PLAY
};
const CLOSE: Request = Request {
    enable: false,
    ..REQUEST
};
const STREAM: Stream = Stream::exact(SID);
fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
fn query(iova: u64) -> Query {
    Query {
        sid: SID,
        iova,
        access: Access::Write,
        privileged: false,
        instruction: false,
    }
}
fn run(removal: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let h = Sim::new(Model::default(), BusAddr(extent(0, 4096).physical));
    let io = Faulty::new(h.mmio(), removal);
    let result = h
        .run_within(ms(1000), async {
            let data = h.alloc(5 * 4096, 4096);
            let mut channel = Smmu::new(io.window(0), Config::v500(BYTES));
            channel.start(&h).await.map_err(kind)?;
            let mut domain =
                Domain::<_, 3>::new(h.alloc(4096, 4096), channel.domain(1).map_err(kind)?).unwrap();
            for _ in 0..2 {
                assert!(domain.give(h.alloc(4096, 4096)).is_ok());
            }
            channel
                .attach(&h, STREAM, &domain, Policy::DEFAULT)
                .await
                .map_err(kind)?;
            let mut port = Socket::new(ModelConfig::default());
            let mut host = Host {
                feedback: true,
                ..Host::default()
            };
            let mut slots = [Slot::EMPTY];
            let mut service = Controller::new(
                &mut slots,
                Bus {
                    domain: &mut domain,
                    invalidator: &mut channel,
                },
                CONFIG,
            )
            .unwrap();
            service.start(&h).unwrap();
            let scratch = &mut [0; wire::REQUEST];
            port.post(REQUEST, 1);
            let opened = service
                .service(&mut host, &mut port, &h, scratch)
                .await
                .map_err(kind)?;
            assert_eq!(opened, Some(Outcome::Enabled(REQUEST.token)));
            let response = port.reply(0);
            let bytes = response.bytes(0x1a).unwrap();
            let mut test_address = 0;
            for (index, desc) in bytes.as_chunks::<20>().0[..4].iter().enumerate() {
                let address = BusAddr(u64::from_le_bytes(desc[..8].try_into().unwrap()));
                let host_addr = u64::from_le_bytes(desc[8..16].try_into().unwrap());
                let len = u32::from_le_bytes(desc[16..].try_into().unwrap());
                let iova = address
                    .untag32(CONFIG.window.sid, u64::from(len))
                    .unwrap()
                    .0;
                let expected = extent(index as u64, len);
                assert_eq!(host_addr, expected.bus.addr.0);
                let last = query(iova + u64::from(len) - 1);
                let translated = h.with_device(|m, cx| m.translate(cx, last)).unwrap();
                assert_eq!(translated, expected.physical + u64::from(len) - 1);
                let mut stamp = [index as u8 + 11];
                h.with_device(|m, cx| m.dma(cx, last, &mut stamp)).unwrap();
                assert_eq!(
                    h.with_bus(|bus| bus.region_mut(data.bus_addr())
                        [(translated - data.bus_addr().0) as usize]),
                    stamp[0]
                );
                test_address = last.iova;
            }
            port.post(CLOSE, 2);
            let closed = service
                .service(&mut host, &mut port, &h, scratch)
                .await
                .map_err(kind)?;
            assert_eq!(closed, Some(Outcome::Disabled(REQUEST.token)));
            service.shutdown(&mut host, &h).await.unwrap();
            assert!(
                h.with_device(|m, cx| m.translate(cx, query(test_address)))
                    .is_err()
            );
            let irq = channel
                .irq_handle()
                .map_err(kind)?
                .take_irq(1)
                .map_err(kind)?
                .unwrap();
            channel.on_irq(&h, irq, Resume::Terminate).map_err(kind)?;
            channel.detach(&h, STREAM).await.map_err(kind)?;
            channel.stop(&h).await.map_err(kind)?;
            Ok(())
        })
        .expect("SMMU DMA hung");
    (h, result)
}

#[test]
fn v500_lease_and_removal() {
    let baseline = Removal::after(u64::MAX);
    let (s, result) = run(&baseline);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GR0).count(), 0);
    assert_eq!(audit::sync(&trace, GR0).count(), 0);
    assert!(baseline.accesses() > 50);
    println!("SMMU {} accesses", baseline.accesses());
    for i in 0..=baseline.accesses() {
        let plan = Removal::after(i);
        match run(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {i}"),
        }
    }
}

#[test]
fn cancelled_hardware_invalidation_recovers_before_release() {
    let h = Sim::new(Model::default(), sim::DMA_BASE);
    let mut channel = Smmu::new(h.mmio(), Config::v500(BYTES));
    h.run(channel.start(&h)).unwrap();
    let mut domain = Domain::<_, 3>::new(h.alloc(4096, 4096), channel.domain(1).unwrap()).unwrap();
    for _ in 0..2 {
        assert!(domain.give(h.alloc(4096, 4096)).is_ok());
    }
    h.run(channel.attach(&h, STREAM, &domain, Policy::DEFAULT))
        .unwrap();
    let mut socket = Socket::new(ModelConfig::default());
    let mut host = Host::default();
    let mut slots = [Slot::EMPTY];
    let mut service = Controller::new(
        &mut slots,
        Bus {
            domain: &mut domain,
            invalidator: &mut channel,
        },
        CONFIG,
    )
    .unwrap();
    service.start(&h).unwrap();
    let scratch = &mut [0; wire::REQUEST];
    socket.post(REQUEST, 1);
    h.run(service.service(&mut host, &mut socket, &h, scratch))
        .unwrap();
    h.with_device(|m, _| m.inject(Injection::Context));
    socket.post(CLOSE, 2);
    assert!(
        h.run_within(us(12), service.service(&mut host, &mut socket, &h, scratch))
            .is_none()
    );
    assert_eq!(service.state(), State::Changing);
    assert_eq!(service.leases(), 1);
    assert_eq!(host.log.len(), 2);
    h.with_device(|m, _| m.repair());
    let (dom, iommu) = service.transport();
    h.run(iommu.stop(&h)).unwrap();
    h.run(iommu.start(&h)).unwrap();
    h.run(iommu.attach(&h, STREAM, dom, Policy::DEFAULT))
        .unwrap();
    h.run(service.shutdown(&mut host, &h)).unwrap();
    assert_eq!(host.log.len(), 3);
    assert_eq!(service.leases(), 0);
    h.run(channel.detach(&h, STREAM)).unwrap();
    h.run(channel.stop(&h)).unwrap();
}

#[test]
fn send_with_v500() {
    use hw::{NopHal, dma::HostDma, testing::ZeroMmio};
    use smmu_v2::DomainConfig;
    let mut d = Domain::<_, 3>::new(
        HostDma::new([0; 4096], BusAddr(4096)),
        DomainConfig {
            asid: 1,
            ias: 39,
            oas: 40,
            coherent_walk: false,
        },
    )
    .unwrap();
    let mut iommu = Smmu::new(ZeroMmio, Config::v500(BYTES));
    let mut slots = [Slot::EMPTY];
    let mut c = Controller::new(
        &mut slots,
        Bus {
            domain: &mut d,
            invalidator: &mut iommu,
        },
        CONFIG,
    )
    .unwrap();
    let mut host = Host::default();
    let mut socket = Socket::new(ModelConfig::default());
    let mut scratch = [0; wire::REQUEST];
    {
        let f = c.service(&mut host, &mut socket, &NopHal, &mut scratch);
        hw::testing::assert_send(&f);
        println!("v500 service {}", size_of_val(&f));
    }
    {
        let f = c.disconnect(&mut host, &mut socket, &NopHal, &mut scratch, 2);
        hw::testing::assert_send(&f);
        println!("v500 disconnect {}", size_of_val(&f));
    }
    {
        let f = c.shutdown(&mut host, &NopHal);
        hw::testing::assert_send(&f);
        println!("v500 shutdown {}", size_of_val(&f));
    }
}
