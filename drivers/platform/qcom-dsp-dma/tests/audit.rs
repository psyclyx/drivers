//! SMMUv2 v500 controller, real page tables, invalidation and fault path.
use hw::{
    DmaBuffer, Kind, Mmio,
    time::{ms, us},
};
use iommu::{Access, Prot};
use probe::{Faulty, Removal, audit};
use qcom_dsp_dma::{Controller, Error, Fault, Request, Slot, State, Window};
use sim::{DMA_BASE, Sim};
use smmu_v2::{Config, Controller as Smmu, Domain, Policy, Query, Resume, Stream, regs::GR0};
use smmu_v2_model::{BYTES, FIRST, Injection, Model};

const STREAM: Stream = Stream { id: FIRST, mask: 7 };
const SID: u16 = FIRST + 3;
const QUERY: Query = Query {
    sid: SID,
    iova: 0x2ffc,
    access: Access::Read,
    privileged: false,
    instruction: false,
};
fn window() -> Window {
    Window::audio(0x1000, 0x8000, u32::from(SID), 0xf).unwrap()
}
fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}

fn cycle(removal: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let h = Sim::new(Model::default(), DMA_BASE);
    let io = Faulty::new(h.mmio(), removal);
    let result = h
        .run_within(ms(1000), async {
            let mut iommu = Smmu::new(io.window(0), Config::v500(BYTES));
            iommu.start(&h).await.map_err(kind)?;
            let mut d =
                Domain::<_, 3>::new(h.alloc(4096, 4096), iommu.domain(1).map_err(kind)?).unwrap();
            for _ in 0..2 {
                assert!(d.give(h.alloc(4096, 4096)).is_ok());
            }
            iommu
                .attach(&h, STREAM, &d, Policy::DEFAULT)
                .await
                .map_err(kind)?;
            let mut slots = [Slot::EMPTY];
            let mut c = Controller::new(&mut slots, &mut d, &mut iommu, window()).unwrap();
            let mut buffer = h.alloc(8192, 4096);
            buffer.write_bytes(4092, b"across16");
            c.start(&h).unwrap();
            let t = c
                .reserve(Request::contiguous(8192, Prot::RW), buffer)
                .ok()
                .unwrap();
            let record = c.map(&h, t).await.map_err(kind)?;
            let tagged = c.port(t).unwrap().tagged().unwrap().bus_addr_at(4092);
            assert_eq!(tagged.0, record.tagged.0 + 4092);
            assert_eq!(tagged.untag32(3, 8).unwrap().0, QUERY.iova);
            let mut bytes = [0; 8];
            h.with_device(|m, cx| m.dma(cx, QUERY, &mut bytes)).unwrap();
            assert_eq!(&bytes, b"across16");
            bytes.copy_from_slice(b"returned");
            let write = Query {
                access: Access::Write,
                ..QUERY
            };
            h.with_device(|m, cx| m.dma(cx, write, &mut bytes)).unwrap();
            c.unmap(&h, t).await.map_err(kind)?;
            let buffer = c.take(t).unwrap();
            let mut got = [0; 8];
            buffer.read_bytes(4092, &mut got);
            assert_eq!(got, bytes);
            c.stop(&h).unwrap();
            assert!(h.with_device(|m, cx| m.translate(cx, QUERY)).is_err());
            let event = iommu
                .irq_handle()
                .map_err(kind)?
                .take_irq(1)
                .map_err(kind)?
                .unwrap();
            iommu.on_irq(&h, event, Resume::Terminate).map_err(kind)?;
            iommu.detach(&h, STREAM).await.map_err(kind)?;
            iommu.stop(&h).await.map_err(kind)?;
            Ok(())
        })
        .expect("SMMU retirement hung");
    (h, result)
}

#[test]
fn all_v500_mmio_boundaries() {
    let baseline = Removal::after(u64::MAX);
    let (s, result) = cycle(&baseline);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GR0).count(), 0);
    assert_eq!(audit::sync(&trace, GR0).count(), 0);
    assert!(baseline.accesses() > 40);
    println!("v500 {} accesses", baseline.accesses());
    for i in 0..=baseline.accesses() {
        let plan = Removal::after(i);
        match cycle(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {i}"),
        }
    }
}

#[test]
fn failed_or_cancelled_hardware_invalidation_requires_recovery() {
    for cancel in [false, true] {
        let h = Sim::new(Model::default(), DMA_BASE);
        let mut iommu = Smmu::new(h.mmio(), Config::v500(BYTES));
        h.run(iommu.start(&h)).unwrap();
        let mut d = Domain::<_, 3>::new(h.alloc(4096, 4096), iommu.domain(1).unwrap()).unwrap();
        for _ in 0..2 {
            assert!(d.give(h.alloc(4096, 4096)).is_ok());
        }
        h.run(iommu.attach(&h, STREAM, &d, Policy::DEFAULT))
            .unwrap();
        let mut slots = [Slot::EMPTY];
        let mut c = Controller::new(&mut slots, &mut d, &mut iommu, window()).unwrap();
        c.start(&h).unwrap();
        let t = c
            .reserve(Request::contiguous(8192, Prot::READ), h.alloc(4096, 4096))
            .ok()
            .unwrap();
        h.run(c.map(&h, t)).unwrap();
        assert!(h.with_device(|m, cx| m.translate(cx, QUERY)).is_ok());
        h.with_device(|m, _| m.inject(Injection::Context));
        let limit = if cancel { us(12) } else { ms(600) };
        let result = h.run_within(limit, c.unmap(&h, t));
        if cancel {
            assert_eq!(result, None);
        } else {
            assert_eq!(
                result,
                Some(Err(Error::Device(Fault::Invalidate(Kind::Timeout))))
            );
        }
        assert_eq!(c.state(), State::Unmapping);
        assert!(c.needs_invalidation());
        assert!(c.take(t).is_err());
        h.with_device(|m, _| m.repair());
        let (dom, controller) = c.transport();
        h.run(controller.stop(&h)).unwrap();
        h.run(controller.start(&h)).unwrap();
        h.run(controller.attach(&h, STREAM, dom, Policy::DEFAULT))
            .unwrap();
        h.run(c.unmap(&h, t)).unwrap();
        assert_eq!(c.pending(), None);
        c.take(t).unwrap();
        c.stop(&h).unwrap();
        h.run(iommu.detach(&h, STREAM)).unwrap();
        h.run(iommu.stop(&h)).unwrap();
    }
}

#[test]
fn production_client_futures_are_send() {
    use hw::{BusAddr, NopHal, dma::HostDma, testing::ZeroMmio};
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
    let mut c = Controller::new(&mut slots, &mut d, &mut iommu, window()).unwrap();
    c.start(&NopHal).unwrap();
    let t = c
        .reserve(
            Request::contiguous(8192, Prot::RW),
            HostDma::new([0; 4096], BusAddr(8192)),
        )
        .ok()
        .unwrap();
    {
        let f = c.map(&NopHal, t);
        hw::testing::assert_send(&f);
        println!("v500 map {}", size_of_val(&f));
    }
    {
        let f = c.unmap(&NopHal, t);
        hw::testing::assert_send(&f);
        println!("v500 unmap {}", size_of_val(&f));
    }
}
